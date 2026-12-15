"""Run one isolated FP32 inference and resource benchmark per model."""
import argparse
import json
import platform
import subprocess
import sys
from time import perf_counter

from common import HERE, RESULTS, ROOT, sha256, write_csv, write_json


def measure(name, device, warmup, repeat):
    import numpy as np
    import psutil
    import torch
    from PIL import Image
    from models.adapters import MODELS, SOURCES, checkpoint_path, load_model, preprocess

    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cudnn.benchmark = False
    device = torch.device(device)
    process = psutil.Process()
    ram_before = process.memory_info().rss
    model, classes = load_model(name, device)
    spec = MODELS[name]
    cp = checkpoint_path(name)
    rng = np.random.default_rng(42)
    images = [Image.fromarray(rng.integers(0, 256, (240+i*12, 100+i*5, 3), dtype=np.uint8))
              for i in range(4)]
    sync = torch.cuda.synchronize if device.type == "cuda" else lambda: None
    rows = []
    family = "torchreid" if name.startswith("osnet") else name.split("_")[0]
    record = dict(spec, model=name, source_revision=SOURCES[family][1],
                  checkpoint_path=cp.relative_to(ROOT).as_posix(), sha256=sha256(cp),
                  weight_bytes=cp.stat().st_size, classifier_classes=classes,
                  parameters=sum(param.numel() for param in model.parameters()),
                  device=torch.cuda.get_device_name(device) if device.type == "cuda" else str(device),
                  torch=str(torch.__version__), cuda=torch.version.cuda, platform=platform.platform())
    with torch.inference_mode():
        for size in (1, 2, 4):
            batch = preprocess(images[:size], name).to(device)
            features = model(batch)
            if features.shape != (size, spec["embedding_dim"]) or not torch.isfinite(features).all():
                raise ValueError(f"Unexpected feature output {features.shape}")
            if not torch.allclose(features.norm(dim=1), torch.ones(size, device=device), atol=1e-5):
                raise ValueError("Feature vectors are not unit normalized")
            if size > 1 and torch.allclose(features[0], features[1], atol=1e-5):
                raise ValueError("Distinct inputs gave the same embedding")
            for _ in range(warmup):
                model(batch)
            sync()
            if device.type == "cuda":
                torch.cuda.reset_peak_memory_stats(device)
            inference, preprocessing = [], []
            rss = process.memory_info().rss
            for _ in range(repeat):
                started = perf_counter()
                preprocess(images[:size], name)
                preprocessing.append((perf_counter() - started) * 1000)
                sync()
                started = perf_counter()
                model(batch)
                sync()
                inference.append((perf_counter() - started) * 1000)
                rss = max(rss, process.memory_info().rss)
            rows.append(dict(model=name, batch_size=size, precision="FP32", warmup=warmup, iterations=repeat,
                             mean_ms=float(np.mean(inference)), p95_ms=float(np.percentile(inference, 95)),
                             p99_ms=float(np.percentile(inference, 99)), preprocessing_mean_ms=float(np.mean(preprocessing)),
                             preprocessing_p95_ms=float(np.percentile(preprocessing, 95)),
                             preprocessing_p99_ms=float(np.percentile(preprocessing, 99)),
                             throughput_images_s=float(size*1000/np.mean(inference)),
                             vram_peak_allocated_bytes=torch.cuda.max_memory_allocated(device) if device.type == "cuda" else None,
                             vram_peak_reserved_bytes=torch.cuda.max_memory_reserved(device) if device.type == "cuda" else None,
                             ram_peak_sampled_rss_bytes=rss, ram_before_model_bytes=ram_before,
                             weight_bytes=record["weight_bytes"], parameters=record["parameters"],
                             embedding_dim=spec["embedding_dim"]))
        try:
            from fvcore.nn import FlopCountAnalysis
            profile = FlopCountAnalysis(model, preprocess(images[:1], name).to(device))
            profile.unsupported_ops_warnings(False).uncalled_modules_warnings(False).tracer_warnings("none")
            record["flops_fvcore_fma_is_one"] = int(profile.total())
            record["flops_unsupported_ops"] = dict(profile.unsupported_ops())
        except Exception as error:
            record["flops_error"] = f"{type(error).__name__}: {error}"
    return dict(record=record, rows=rows)


def run(device, warmup, repeat, names):
    from models.adapters import MODELS, checkpoint_path

    output = RESULTS / "benchmark"
    models = []
    rows = []
    for name in names:
        worker = output / f"{name}.json"
        command = [sys.executable, str(HERE / "benchmark_reid.py"), "--worker", name,
                   "--device", device, "--warmup", str(warmup), "--repeat", str(repeat)]
        try:
            outcome = subprocess.run(command, capture_output=True, text=True, timeout=600)
            if outcome.returncode:
                raise RuntimeError((outcome.stderr or outcome.stdout)[-6000:])
            result = json.loads(worker.read_text(encoding="utf-8"))
            models.append(dict(result["record"], status="verified_smoke_and_benchmark"))
            rows.extend(result["rows"])
        except (RuntimeError, subprocess.TimeoutExpired, OSError, ValueError) as error:
            cp = checkpoint_path(name)
            record = dict(MODELS[name], model=name, status="failed", error=str(error),
                          checkpoint_path=cp.relative_to(ROOT).as_posix())
            if cp.exists():
                record.update(weight_bytes=cp.stat().st_size, sha256=sha256(cp))
            models.append(record)
        print(name, models[-1]["status"], flush=True)
    path = RESULTS / "model_manifest.json"
    manifest = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    previous = {model["model"]: model for model in manifest.get("models", [])}
    previous.update((model["model"], model) for model in models)
    benchmark = output / "resource_benchmark.csv"
    if benchmark.exists():
        from common import read_csv
        rows = [row for row in read_csv(benchmark) if row["model"] not in names] + rows
    if rows:
        write_csv(benchmark, rows, tuple(rows[0]))
    manifest.update(models=list(previous.values()), benchmark_images="deterministic synthetic RGB crops, seed 42",
                    benchmark_scope="GPU-synchronized forward includes L2 normalization, preprocessing excludes decode and host-to-device transfer",
                    checkpoint_verification="official Re-ID source, SHA-256, safe tensor load, strict state match, unit-norm smoke")
    write_json(path, manifest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--warmup", type=int, default=30)
    parser.add_argument("--repeat", type=int, default=150)
    parser.add_argument("--worker")
    parser.add_argument("--models", nargs="+")
    args = parser.parse_args()
    if args.warmup < 1 or args.repeat < 2:
        parser.error("Require at least one warmup and two timed iterations")
    if args.worker:
        write_json(RESULTS / "benchmark" / f"{args.worker}.json",
                   measure(args.worker, args.device, args.warmup, args.repeat))
    else:
        from models.adapters import MODELS
        run(args.device, args.warmup, args.repeat, args.models or list(MODELS))


if __name__ == "__main__":
    main()
