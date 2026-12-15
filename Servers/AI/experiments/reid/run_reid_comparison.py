"""Run the six-model comparison only after consent and human identity review."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import subprocess
import sys
from zipfile import ZIP_DEFLATED, ZipFile

from common import CONSENT, DATA, HERE, RESULTS, ROOT, atomic_write, read_csv, sha256, write_csv, write_json

BENCHMARK = RESULTS / "benchmark/resource_benchmark.csv"
PARAMETERS = RESULTS / "inference_parameters.csv"
MODEL_MANIFEST = RESULTS / "model_manifest.json"
PUBLICATION = RESULTS / "confluence_manifest.json"
OUTPUT = RESULTS / "model_comparison"
STATUS = RESULTS / "comparison_status.json"
RUN_ID = re.compile(r"[0-9]{8}T[0-9]{12}Z")


def package(run):
    status = json.loads((run / "run_manifest.json").read_text(encoding="utf-8"))
    if status["status"] != "complete" or status["completed_models"] != 6:
        raise ValueError("The comparison ZIP requires a successful six-model run")
    output = ROOT / "tmp/reid_model_comparison.zip"
    results = [file for file in run.rglob("*") if file.is_file() and file.suffix in {".csv", ".json", ".png"}]
    shared = [BENCHMARK, PARAMETERS, MODEL_MANIFEST, PUBLICATION]
    code = [*HERE.glob("*.py"), *HERE.glob("*.md"), *HERE.glob("*.txt"), *HERE.glob("*.html"), *HERE.glob("*.js"),
            *(HERE / "configs").glob("*.json"), *(HERE / "configs").glob("*.csv"), *(HERE / "models").glob("*.py")]

    def write(handle):
        with ZipFile(handle, "w", ZIP_DEFLATED) as archive:
            for file in sorted(set(results+shared+code)):
                if file.is_file():
                    archive.write(file, file.relative_to(ROOT).as_posix())
    atomic_write(output, write, binary=True)
    with ZipFile(output) as archive:
        if archive.testzip() is not None:
            raise OSError("Comparison archive integrity check failed")
    print(output)


def model_inputs():
    from models.adapters import MODELS

    candidates = {row["model"]: row for row in json.loads(MODEL_MANIFEST.read_text(encoding="utf-8"))["models"]}
    counts = {row["model"]: row for row in read_csv(PARAMETERS)}
    bench = {row["model"]: row for row in read_csv(BENCHMARK) if row["batch_size"] == "1"}
    if any(set(table) != set(MODELS) for table in (candidates, counts, bench)):
        raise ValueError("Expected archived benchmark and parameter records for the six prepared models")
    for name, candidate in candidates.items():
        if candidate["status"] != "verified_smoke_and_benchmark" or int(counts[name]["total_parameters"]) != candidate["parameters"]:
            raise ValueError(f"Inconsistent prepared model record for {name}")
    return candidates, counts, bench


def run(split_file, device, batch_size, verify_review, protocol_settings, consent):
    label_file = DATA / "identity_annotations.csv"
    labels = read_csv(label_file) if label_file.exists() else []
    if split_file is None or not labels or not verify_review:
        reason = ("awaiting_human_identity_annotations" if not labels else
                  "awaiting_grouped_split" if split_file is None else "awaiting_human_review_confirmation")
        write_json(STATUS, {"status": reason, "annotation_rows": len(labels)})
        print(reason)
        return None
    from evaluate_reid import build_protocol, evaluate
    from plot_results import evaluation_plots

    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    output = OUTPUT / run_id
    try:
        protocol = build_protocol(DATA, split_file, output / "protocol", consent=consent, **protocol_settings)
        candidates, counts, bench = model_inputs()
    except (ValueError, OSError, KeyError) as error:
        write_json(STATUS, {"status": "protocol_unavailable", "reason": str(error)})
        print(str(error))
        return None
    ids = sorted({row["crop_id"] for bundle in protocol.values() for role in ("query", "gallery")
                  for row in bundle[role]})
    crop_list = output / "protocol/embedding_crop_list.csv"
    write_csv(crop_list, ({"crop_id": key} for key in ids), ("crop_id",))
    audit_path = output / "protocol/protocol_audit.json"
    audit = json.loads(audit_path.read_text(encoding="utf-8"))
    inputs = {consent: audit["consent_sha256"], split_file: audit["split_sha256"], label_file: audit["label_sha256"],
              DATA / "crop_manifest.csv": audit["crop_manifest_sha256"]}
    successes, cohorts, failures = [], [], {}
    for name, candidate in candidates.items():
        embedding_file = RESULTS / "embeddings" / run_id / f"{name}.npz"
        command = [sys.executable, str(HERE / "extract_embeddings.py"), "--model", name,
                   "--crop-list", str(crop_list), "--output", str(embedding_file), "--consent-list", str(consent),
                   "--device", device, "--batch-size", str(batch_size)]
        try:
            if any(sha256(path) != digest for path, digest in inputs.items()):
                raise ValueError("Reviewed inputs changed during the run. Start a new comparison.")
            subprocess.run(command, check=True)
            if any(sha256(path) != digest for path, digest in inputs.items()):
                raise ValueError("Reviewed inputs changed during embedding extraction.")
            metrics = evaluate(protocol, embedding_file, output / name)
            cost = counts[name]
            successes.append(dict(model=name, **metrics, total_parameters=int(cost["total_parameters"]),
                                  inference_parameters=int(cost["inference_parameters"]),
                                  flops_fvcore_fma_is_one=candidate.get("flops_fvcore_fma_is_one"),
                                  batch1_mean_ms=float(bench[name]["mean_ms"]), batch1_p99_ms=float(bench[name]["p99_ms"])))
            cohorts.extend(dict(model=name, **row) for row in read_csv(output / name / "cohorts.csv"))
        except (subprocess.CalledProcessError, ValueError, OSError) as error:
            failures[name] = str(error)
    if successes:
        write_csv(output / "model_comparison.csv", successes, tuple(successes[0]))
        write_csv(output / "cohort_comparison.csv", cohorts, tuple(cohorts[0]))
        evaluation_plots(output, BENCHMARK)
    status = dict(status="complete" if successes and not failures else "partial" if successes else "failed",
                  run=run_id, completed_models=len(successes), failures=failures,
                  model_manifest_sha256=sha256(MODEL_MANIFEST), benchmark_sha256=sha256(BENCHMARK),
                  inference_parameters_sha256=sha256(PARAMETERS), publication="pending")
    write_json(output / "run_manifest.json", status)
    write_json(STATUS, status)
    return output if status["status"] == "complete" else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--split", type=Path, help="CSV with video,split,role,session")
    parser.add_argument("--consent-list", type=Path, default=CONSENT)
    parser.add_argument("--confirm-human-review", action="store_true")
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--only-package", metavar="RUN_ID", help="Package a complete run without rerunning inference")
    parser.add_argument("--publish", action="store_true", help="Publish aggregate results and PNGs to Confluence")
    opts = parser.parse_args()
    if opts.batch_size < 1:
        parser.error("--batch-size must be positive")
    if opts.only_package and not RUN_ID.fullmatch(opts.only_package):
        parser.error("--only-package requires the run ID in comparison_status.json")
    if opts.only_package:
        output = OUTPUT / opts.only_package
    else:
        config = json.loads((HERE / "configs/evaluation.json").read_text(encoding="utf-8"))
        output = run(opts.split, opts.device, opts.batch_size, opts.confirm_human_review, config, opts.consent_list)
    if output is None:
        return
    status_file = output / "run_manifest.json"
    status = json.loads(status_file.read_text(encoding="utf-8"))
    if status["status"] != "complete":
        raise ValueError("A completed six-model run is required")
    failure = None
    if opts.publish:
        from publish_comparison import publish
        try:
            publish(output, PUBLICATION)
            status.update(publication="published")
            status.pop("publication_error", None)
        except (RuntimeError, ValueError, OSError) as error:
            failure = str(error)
            status.update(publication="failed", publication_error=failure)
        write_json(status_file, status)
        if STATUS.exists() and json.loads(STATUS.read_text(encoding="utf-8")).get("run") == output.name:
            write_json(STATUS, status)
    package(output)
    if failure:
        raise SystemExit(f"Local comparison ZIP is ready. Confluence publication failed: {failure}")


if __name__ == "__main__":
    main()
