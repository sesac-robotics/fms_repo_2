# Runnable persistent-producer no-motion assembly

Implemented `Servers/AI/experiments/person_following_v2/on_device/assembly.py`, `passthrough.py`, `mjpeg_parts.py` and focused `test_assembly.py`, after reading W3 application_boundary_review.md. Existing source lanes remain isolated: Controller loaded from explicit W3 source path, no peer files moved/edited and no final integration/deployment. CPU container only, no Pi/camera/GPU/serial lease used. Original measured logs unchanged. Baseline fb70200f2a965238a62d039d1b4358c381df21d7.

## Working assembly

One spawned producer constructs DirectNCNN exactly once, holds Net and SelectedLock across frames and emits strict v1 packets. File input is explicit existing file, HTTP stream input consumes only an existing MJPEG URL through latest-only reader. No camera device input, motor/ROS imports or writes. Selection is either explicitly supplied normalized bbox or explicitly authorized sole-current-person selection; integer ID/generation are CLI inputs. Before successful selection packets remain invalid diagnostics and the app is not opened. No confidence-based relock occurs after sticky loss. Unknown range/bearing remain null.

Producer-to-driver mailbox is capacity one, overwriting pending packets rather than accumulating backlog. Producer's full packet log is independent of coalesced downstream delivery. Driver opens actual common Controller only on first valid selected packet, with exact source/epoch/ID/generation and waits acknowledgment; submissions and EOF requests are sequential send/ack, never pipelined behind other commands. Application's capacity-one pending passthrough jobs may coalesce further. Passthrough performs no model load/inference, returning already-produced JSON; the real Net and selection state stay in the persistent producer process.

Producer completion/error closes its event Pipe; driver observes actual EOF/process death even without final observation packet, sends acknowledged app EOF and verifies actual Controller.latest and session token are cleared. Driver never submits after that retirement handshake. Existing independent application watchdog remains active during producer/inference stalls. No implicit reopen on expired session. Driver wall bound is seconds+5, producer video/stream bound is explicit seconds/frames; shutdown terminates/joins producer/application. The trusted session state file is exclusively flock-locked for assembly lifetime, requires strictly advancing epoch per source, persists the claimed epoch with fsync before producer start. Restart cannot silently reuse epoch when the same intact state file is supplied. State-file provenance/backup and single trusted caller remain operational responsibilities.

CLI accepts explicit controller source module, model param/bin/blob names, input file or stream, source/epoch/target/generation, session-state file, output directory and bounded runtime. Linux/Pi uses fcntl; not a Windows-native runner. Stream parser supports the inspected existing content-length MJPEG format only; unexpected formats fail closed. Source capture time is producer-local ingress/decode-completion for streams or file-read completion for videos, labeled `producer-local-ingress-only-not-sensor`. Raw sensor clock mapping/uncertainty not asserted. NoSafetyEvidence, zero proposal bounds and actual NoMotionSink remain in place, so accepted diagnostic packets cannot grant readiness.

## Real CPU dry runs

Fresh runtime `/tmp/fms-dev/v2-persistent-assembly` prepared by repository helper from mapped W1 source with prescribed PYTHONPATH/PYTHONDONTWRITEBYTECODE. Controller injected directly from `/workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py`; no peer source copy needed. Existing task NCNN dependency target `/tmp/fms-dev/v2-ncnn-real/deps` and previously exported/hashed model reused, no installs/downloads. Resource/config snapshot provenance unchanged from earlier reports.

Recorded real v1 replay: first 64 unchanged packets from prior user-present log; original hash `3503c3411c5fc45a30faddfb49a039053a05363c8c5281fbfd5fdc23761cadc4`. Forty preselection-invalid diagnostics were not used to open app. Twenty-four packets submitted, twelve actual controller deliveries after coalescing, all outputs zero, EOF acknowledged, latest null. Real files: runtime `recorded-v1.jsonl`, `replay-run/producer-observations.jsonl`, `replay-run/assembly-summary.json`.

Actual NCNN file dry run: same explicitly consented video from prior phases, 16 frames, existing normalized bbox fixture for that offline input. Producer reported model_loaded once and producer_done frames=16/model_loads=1. Sixteen produced/submitted packets, three actual controller deliveries before EOF/coalescing, all outputs zero, latest null after EOF acknowledgment. Net and selected lock persisted throughout frames. Model/checkpoint/video hashes unchanged from on_device_measured.md; no broad accuracy/performance claim from this assembly smoke. Real files: runtime `ncnn-run/producer-observations.jsonl`, `selection.json`, `assembly-summary.json`; state `ncnn-state.json` epoch0. No dry-run timing substituted for previous Pi measurements.

Focused end-to-end replay test uses eight selected real packets in a new temporary subset without modifying original. Normal EOF case: eight submitted/four actual zero outputs, transport_eof invalidation and acknowledgment. Paused-producer case: bounded 400 ms replay pause after first valid packet with 150 ms app deadline; app independently expired while producer remained alive, one zero output, subsequent submission rejected, EOF still acknowledged and latest null. These exercise full producer/driver/passthrough/spawned-app/common-Controller path, not helper-only mocks. Test log `/tmp/fms-dev/v2-persistent-assembly/assembly-e2e-test.log`. Temporary derived fixtures removed by test cleanup.

## Exact runnable commands

From `/tmp/fms-dev/v2-persistent-assembly`, test:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime /usr/bin/python experiments/person_following_v2/on_device/test_assembly.py --recorded-v1 recorded-v1.jsonl --controller-module /workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py
```

Actual NCNN command executed (requires fresh output/state or an advancing epoch on repeat):

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/fms-dev/v2-ncnn-real/deps:/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime /usr/bin/python experiments/person_following_v2/on_device/assembly.py --video /workspace/fms_repo_2/Servers/AI/data/test_dataset/dynamic/forward_backward/1_forward_backward_20261124_152311_334986.mp4 --param /tmp/fms-dev/v2-ncnn-real/model/model.ncnn.param --weights /tmp/fms-dev/v2-ncnn-real/model/model.ncnn.bin --input-blob in0 --output-blob out0 --controller-module /workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py --source offline-assembly-selected --epoch 0 --target-id 1 --generation 1 --selection-bbox 0.49023337 0.31151276 0.65395808 0.93940570 --session-state /tmp/fms-dev/v2-persistent-assembly/ncnn-state.json --output /tmp/fms-dev/v2-persistent-assembly/ncnn-run --frames 16 --seconds 8 --deadline-ms 1000
```

Future Pi stream command, **not executed or staged**, only after coordinator source review and renewed exclusive stream lease. Coordinator must explicitly provide reviewed Controller module path, fresh output path and advancing epoch, so these inputs fail if unset instead of inventing paths/state:

```sh
cd /home/pinky/pf-v2-ncnn-1207
PYTHONDONTWRITEBYTECODE=1 venv/bin/python assembly.py --stream http://127.0.0.1:5000/video_feed --param model/model.ncnn.param --weights model/model.ncnn.bin --input-blob in0 --output-blob out0 --controller-module "${REVIEWED_CONTROLLER_MODULE:?explicit reviewed source path required}" --source pi-assembled-ingress --epoch "${NEXT_SOURCE_EPOCH:?persisted next epoch required}" --target-id 1 --generation 1 --sole-person --session-state assembly-session-state.json --output "${FRESH_OUTPUT:?fresh task output directory required}" --frames 500 --seconds 25 --deadline-ms 1000
```

This command requires lane source assembly.py/application.py/passthrough.py and its side-effect-free dependencies to be staged together by a separately authorized coordinator step. The W3 module path remains explicit and outside W1 lane, not silently moved into this assembly. Sole-person selection must be user-authorized for the actual scene; fixture IDs never prove identity. 1000 ms is an explicit no-motion experiment liveness parameter, not a changed robot safety threshold or validated stop bound.

## Fingerprints and remaining limits

assembly.py SHA256 `2c0985b18fc98a048e2452fdc5a0a4a99d2590d54bf05898b4f76b8fbfd50f5b`; test log `34f90095d27cded85e5a64c3cc826297c262ab28b436efff3601921f87fee598`; replay summary `711923f8d9a54464ee9ef784eb3ab3b03d3311ae7765afdb0a5f7bb446c57f9b`; NCNN summary `a45931c3f576a4db14605454599a16d9b2ede9d44d745fd59ad55c3d6a647a02`. `git diff --check` passed. Results remain task artifacts, not Git source/data commits.

No live assembly deployment/performance validation, calibrated range, trusted exposure clock mapping, independent fresh safety or motion authority. Passthrough retains per-job spawn overhead and diagnostic event histories; producer model loading/state no longer does. This is bounded trusted local assembly, not a hardened service. EOF intentionally discards queued/in-flight late work; full producer diagnostics preserve emitted packets, but no delivery-completeness claim. Timer remains OS-scheduled; external application-death supervision and original motor watchdog/gates remain required. Supervisor must never restart with a pruned/reset session-state file. Coordinator review/independent QA and any future device run remain outstanding.
