# Pi offline NCNN measurements, 2026-12-07

Completed real CPU export, Pi isolated-venv staging, one-frame comparison, 32-frame smoke and two 300-frame runs. Pi lease released after final read-only hashes/pip check; no camera/serial/motor/GPU use, production changes or global package installation. HEAD remained `fb70200f2a965238a62d039d1b4358c381df21d7`. Source remains uncommitted lane-local work. Prior planning reports are superseded by these measured results.

## Scope and results

Pi CPython 3.12.3 aarch64, NumPy 1.26.4, existing OpenCV 4.10.0.84. Task root `/home/pinky/pf-v2-ncnn-1207`; venv created with `python3 -m venv --system-site-packages <root>/venv`. Only NCNN 1.0.20261020, tqdm 4.70.1 and portalocker 4.4.2 installed there. Torch/Ultralytics were not installed on Pi. CPU NCNN uses two threads, Vulkan and fp16 packed/storage/arithmetic disabled for reported benchmark runs. No affinity or OpenCV thread cap was set. CPU percent uses 100%=one logical core. No warmup discard; model load is excluded, file reading and processing included. Single sequential run each, no uncertainty interval or accuracy labels.

| Metric | Detection each frame | Detection every 3 frames + MIL |
|---|---:|---:|
| Frames | 300 | 300 |
| Elapsed seconds | 18.6073 | 19.5761 |
| Processing FPS | 16.1227 | 15.3248 |
| File read + processing P50/P95/P99 ms | 61.70 / 63.97 / 64.96 | 68.60 / 100.55 / 102.94 |
| Detector preprocess/infer/decode P50/P95/P99 ms | 60.46 / 62.68 / 63.84 | 63.93 / 66.42 / 66.98 |
| Tracker update P50/P95/P99 ms | N/A | 57.84 / 71.67 / 73.39 |
| Process CPU percent, one-core basis | 190.84 | 186.62 |
| Peak RSS KiB | 119432 | 131184 |
| Temperature start/end/max C | 58.95 / 63.35 / 65.00 | 62.25 / 63.35 / 64.45 |
| Evidence age P50/P95/P99 ms | 0.0044 / 0.0072 / 0.0114 | 82.68 / 171.09 / 175.27 |
| Frames evidence age >200 ms | 0 | 1 |

MIL did not improve throughput. Each detector tick chooses the highest-confidence person independently and resets MIL: this is a timing experiment, not target continuity. No operator target selected, no arbitrary target ID, control status invalid throughout, distance and accuracy unknown. Evidence age is time since completion of the most recent detection, so it excludes detector latency and does not measure sensor age. The 200 ms count is descriptive, not a changed safety threshold. File read/start timestamps are not camera exposure/E2E; compare only equivalent processing scopes against DS. Temperatures sampled at frame completion; RSS is process peak, not total device RAM. No thermal throttling claim is made. Each run had outer timeout 120 s and inner limit 115 s; all completed 300 frames without timeout.

## Output contract and parity

Real export produced input `in0` BCHW `[1,3,320,320]`, output `out0` shape `[84,2100]`: pixel xywh plus 80 class probabilities. Initial Nx6 decoder correctly rejected it; adapter now explicitly decodes raw output, selects person class 0, confidence >=0.25, IoU NMS 0.7 and returns normalized boxes. No hidden auto-download/install is called by the direct adapter. Four adapter tests and three protocol tests passed afterward.

Host CPU Torch versus host NCNN, identical first-frame preprocessed tensor: same one person; reference confidence 0.8794112206 vs NCNN 0.8794113994, normalized box coordinate difference below 1e-6; raw max absolute difference 0.0025787354. Host/Pi comparison uses independently decoded/preprocessed first video frame. Initial Pi default precision raw allclose failed (max absolute 29.077), although decoded one-person box/score were close. Disabling fp16 packed/storage/arithmetic improved decoded box difference but full tensor comparison still failed (max absolute 18.3003); no full numeric parity claim is made. Default precision smoke was preserved separately, not used for main measurements.

Final Pi first-frame decoded box `[0.49010019,0.31157303,0.65427542,0.93930016]`, score 0.87977254 vs host NCNN box `[0.49023337,0.31151276,0.65395808,0.93940570]`, score 0.87941140. After the initial raw failure, a decoded comparison criterion was explicitly added: equal person count, each normalized coordinate within 0.01 and confidence within 0.02. It passed; this is a post-failure smoke criterion, not prespecified validated accuracy tolerance. Raw divergence and differences in host/Pi preprocessing/backend precision remain unresolved. One frame is insufficient for model-wide equivalence. Final 32-frame smoke ran in 2.1151 s with 15.1293 FPS, max temperature 61.7 C.

## Provenance and exact operations

Selected coordinator-approved consented video: `/workspace/fms_repo_2/Servers/AI/data/test_dataset/dynamic/forward_backward/1_forward_backward_20261124_152311_334986.mp4` (host equivalent under `C:/Users/EXAMPLE/Desktop/Porygon/fms_repo_2`). Consent CSV line 3 TRUE was supplied by coordinator. Size 3,754,340 bytes. SHA256 verified before transfer and on Pi `input/selected.mp4`: `1dd14201e4224c7e6ec94ab0d9b591d790d7d579c6cee96547e7aa2183f64c08`. Only this one video copied, no directories/datasets.

Export task root `/tmp/fms-dev/v2-ncnn-real` in strawberry-ai; packages installed with `--target <root>/deps`, leaving global packages unchanged. Existing Torch 2.15.0+cu134 and Ultralytics 8.4.218 reused. Download command: `/usr/bin/python -m pip download --only-binary=:all: --no-deps --dest <root>/wheels ncnn pnnx==20260526`. Wheel metadata inspected before target install. Export deps require existing Torch and ncnn's NumPy/requests/tqdm/portalocker; no large system dependencies installed. Target install: `/usr/bin/python -m pip install --no-index --no-deps --target <root>/deps <root>/wheels/*.whl`.

`export_cpu.py` copied into task root and run there via existing `/usr/bin/python`, `PYTHONDONTWRITEBYTECODE=1`, `PYTHONPATH=<root>/deps:/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime`. Script sets CUDA_VISIBLE_DEVICES empty, YOLO_AUTOINSTALL=False, YOLO_OFFLINE=True, task-owned YOLO_CONFIG_DIR; it denies Python socket connection and replaces check_requirements with fail-fast checks. Only verified checkpoint copied. It did not install, use GPU or modify existing global dependencies. Network was blocked in Python, not container network namespace; installed PNNX subprocess performed local export only. First call failed because simplify=False is unsupported for this NCNN exporter; corrected call `model.export(format='ncnn', imgsz=320, batch=1, device='cpu', quantize=None)` succeeded in 3.7 s. No ONNX path used.

Pi download/install commands via the venv were `pip download --only-binary=:all: --no-deps --dest <root>/wheels ncnn`, then analogous tqdm/portalocker download after inspecting missing dependency modules, followed by `pip install --no-index --no-deps <explicit-wheel-files>`. No sudo/apt/global pip. A quoting failure prevented the first combined install/probe command from executing; corrected command succeeded. Final `pip check` reported only inherited Adafruit packages missing adafruit-blinka; this preexisting system-site inconsistency was not repaired. NCNN inference itself succeeded.

SSH/SCP used coordinator-supplied key `C:/Users/EXAMPLE/.ssh/example_robot_key`, BatchMode=yes, ConnectTimeout=8, pinky@192.0.2.10. Explicit model param/bin/metadata and source files copied; no model directory recursion to Pi. Each Pi run from task root: `PYTHONDONTWRITEBYTECODE=1 timeout 120 venv/bin/python run_direct.py --mode smoke --frames 32 --seconds 110`, then `--mode detect --frames 300 --seconds 115`, then `--mode track --frames 300 --seconds 115`. Independent fresh processes. A first smoke failed raw allclose before writing results; corrected script reports both raw failure and decoded pass. The initial successful default precision result was moved to `results/smoke-default-precision.json` before the final smoke, preserving evidence.

SHA256 values:

| Artifact | SHA256 |
|---|---|
| yolo26n.pt checkpoint | 9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef |
| x86_64 ncnn 1.0.20261020 cp312 wheel | fe5e25b45554d9cafbcd6ed03160bf91e7b24dfab9160215004142a85572d000 |
| x86_64 pnnx 20260526 wheel | 9990d88b77c4fab8fa120fda40ba371c6237a4c5b1134a81e6f1162aa65177bf |
| aarch64 ncnn 1.0.20261020 cp312 wheel | 6dc5b1f38953ee91b84e4600707609feed652230d21753b7d8915f3738f9b7a8 |
| portalocker 4.4.2 wheel | e661b91af34fc1806740f8e0e42990fe55cd85cbae55675ac48a400a9656a51b |
| tqdm 4.70.1 wheel | c293e525e6fef9c20e8728fd4612df02a0aa31bb5fe91ecd93e123b1b7bffa73 |
| model.ncnn.param | 906bfc2faab37ce4f351cd31dd3247e74e1c4c48b65fc2f133bdd477e52a9159 |
| model.ncnn.bin | 46b25571cb0d1edfba4c977927c37dde751cb9a84438cc3968ca47c96e77d9ed |
| metadata.yaml | 48134ff3fd616c385f286ddada0253ec258019f6d9fb36b20db15901d7d18677 |
| final Pi ncnn_adapter.py | 420d4dac99a8de772fe45df9779caa5f94fc5d404a251e01e5f37a5d6787c934 |
| Pi run_direct.py | a84c28cc5d1b6dc42bbe446c5ff6654f0231c6ba76b92538d4355449a08eb375 |
| results/smoke.json | bb128a88dd4d1f7b16235ab502b2ea34b3e3f3f262e4aae20aaded2235629eb0 |
| results/detect.json | 1ed3b9180713c459e09586844eeec6389a1795fe837e2bf37ef9b5d6b0574407 |
| results/track.json | 146368905c0a8b32085dcff0c1c29e658327349c11951394379ba9945ec73892 |

Raw results preserved on Pi task root and copied to local chat scratch `pi-results`, not committed. Host parity at `/tmp/fms-dev/v2-ncnn-real/parity.json`, copied to scratch `host-parity.json`. Export/checkpoint/wheels remain task artifacts, not Git content. Source/tests/reports only belong in review.

Final offline validation used prepare_runtime with source `/workspace/orca_workspace/fms_repo_2/v2-w1`, fresh run `/tmp/fms-dev/v2-ncnn-final-tests`, prescribed environment; from runtime `experiments/person_following_v2/on_device`, `/usr/bin/python -m unittest -v test_ncnn_adapter test_observation` passed seven tests in 0.039 s. Snapshot hashes/provenance unchanged from on_device.md. `git diff --check` passed. No safety thresholds changed.

Remaining: independent QA, broader labeled accuracy/parity, more efficient tracker or detector-only decision, operator target-lock association, real capture clock/freshness validation. Camera access is not required to interpret these offline results; request a separate exclusive camera lease only if coordinator approves the next live-capture validation phase. No camera lease is assumed.
