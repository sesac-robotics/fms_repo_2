# Direct serialized v1 delivery

Replaced per-packet passthrough process spawning in the actual assembly with `receive_v1`. Persistent NCNN producer/model/SelectedLock remain unchanged across frames. Generic spawned fake-inference tests remain a separate diagnostic path. No Pi/camera/GPU/serial access or staging/deployment; coordinator review required before device run. Baseline fb70200f2a965238a62d039d1b4358c381df21d7. This supersedes the passthrough runtime path and delivery-drop results in on_device_minimal_assembly.md; historical evidence is unchanged.

## Small implementation change

`application.py` has one internal serialized deliver operation shared by receive_v1 and generic worker results. It checks watchdog immediately before mutation, internal session token, strict bounded v1 JSON, exact source/epoch/selected target/generation and advancing packet/frame order. It calls actual injected Controller.receive and NoMotionSink on the owning event loop, then returns accepted/receive timestamp acknowledgment. EOF/deadline retires the token and clears controller latest; delayed old-token packets/results cannot restore cache. No worker is launched for receive_v1. Controller source is still an explicit module path, with no peer edit/copy or sensor-clock/safety mapping invented.

`assembly.py` opens after real selection, retains returned token and sends receive_v1 with sequential acknowledgments. It no longer loads passthrough.py or submits jobs in the runtime path. File/replay producer waits for each acknowledged packet, so offline packets are not gratuitously discarded; invalid preselection diagnostics are logged/acknowledged without opening a falsely identified controller. Existing stream input keeps the capacity-one latest-only mailbox, so live overload can still coalesce frames by design. EOF has its own acknowledged handshake and no subsequent submission. Producer EOF is observed through process/event channel, independent of final packet.

No per-frame model construction, process initialization or changing selection state ownership. One producer and one application process; stream reader, when explicitly used later, remains inside producer. Generic submit path can still spawn blocking fake inference to challenge the independent event loop, but assembly does not call it. App loop checks timer every iteration, including sustained command traffic. Timer uses arrival liveness; zero bounds/NoSafetyEvidence/null range and untrusted ingress clock preserve no-motion behavior.

## Real CPU runs

Runtime `/tmp/fms-dev/v2-direct-receive`, prepared by helper from mapped W1 worktree with prescribed environment. Actual common Controller injected directly from `/workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py`. Existing NCNN dependencies and model reused read-only from prior task-owned `/tmp/fms-dev/v2-ncnn-real`, no downloads/install or peer moves.

| Result | Actual NCNN same video | Recorded user-present v1 replay |
|---|---:|---:|
| Producer packets | 16 | 388 |
| Preselection invalid diagnostics | 0 | 40 |
| Packets submitted/delivered/accepted | 16 / 16 / 16 | 348 / 348 / 348 |
| NCNN model loads | 1 | 0 (replay) |
| Per-packet worker starts | 0 | 0 |
| Driver elapsed seconds | 0.399247 | 8.154586 |
| Direct receive ACK P50/P95/P99 ms | 0.1944 / 0.2386 / 0.2747 | 0.1899 / 0.3360 / 0.8298 |
| NoMotionSink outputs | 16 zero | 348 zero |
| EOF acknowledgment / final latest | true / null | true / null |

ACK timings are driver send-to-reply monotonic intervals, including local IPC/controller work; not sensor E2E or total inference latency. Driver elapsed starts after child process creation and includes child initialization/inference/replay pacing/EOF handshake, excludes final process shutdown; not a steady-state FPS benchmark. Replay uses 20 ms pacing, historical packet capture values unchanged, and no old source time is subtracted from receiver time. Actual NCNN video is the previously consented forward_backward MP4; model/checkpoint/video hashes unchanged. Initial offline bbox fixture explicit for that same input, target1/gen1; no human identity claim. File timestamps/stream ingress are not sensor exposure. No range/calibration/readiness invented.

## Meaningful fault tests

Five spawned-application integration tests passed in 1.446 s against actual common Controller: direct receive ACK with zero workers, retired direct token rejected, independent expiry; generic busy-inference expiry (100.482596 ms for configured 100 ms), real worker kill EOF plus explicit EOF, delayed old-session callback rejection, pending overwrite on generic test path. All actual sink outputs zero. Generic spawn results are not runtime delivery/performance claims.

Focused whole-assembly test additionally passed: eight selected real packets yielded exactly eight submitted/eight delivered zero outputs and EOF ACK; paused recorded producer remained alive across a 150 ms deadline, yielded one zero output, expired cache, refused next packet and acknowledged EOF. No mocks-only inference conclusion: the separate 16-frame NCNN run above actually loaded/decoded the existing model and delivered every packet. No repeated live trial or broad model sweep.

## Runnable commands and artifacts

From runtime `/tmp/fms-dev/v2-direct-receive`:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime /usr/bin/python experiments/person_following_v2/on_device/test_application_integration.py --controller-module /workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py -v
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python experiments/person_following_v2/on_device/test_assembly.py --recorded-v1 recorded-v1.jsonl --controller-module /workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py
```

Actual NCNN invocation:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/fms-dev/v2-ncnn-real/deps:/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime /usr/bin/python experiments/person_following_v2/on_device/assembly.py --video /workspace/fms_repo_2/Servers/AI/data/test_dataset/dynamic/forward_backward/1_forward_backward_20261124_152311_334986.mp4 --param /tmp/fms-dev/v2-ncnn-real/model/model.ncnn.param --weights /tmp/fms-dev/v2-ncnn-real/model/model.ncnn.bin --input-blob in0 --output-blob out0 --controller-module /workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py --source offline-direct-selected --epoch 0 --target-id 1 --generation 1 --selection-bbox 0.49023337 0.31151276 0.65395808 0.93940570 --session-state /tmp/fms-dev/v2-direct-receive/ncnn-state.json --output /tmp/fms-dev/v2-direct-receive/ncnn-run --frames 16 --seconds 8 --deadline-ms 1000
```

Replay invocation: same assembly command with `--replay recorded-v1.jsonl --source pi-live-operator-sole-person --epoch 1 --target-id 1 --generation 1 --session-state /tmp/fms-dev/v2-direct-receive/replay-state.json --output /tmp/fms-dev/v2-direct-receive/replay-run --frames 388 --seconds 15`, same explicit Controller path, no model arguments. Original recorded file hash remains `3503c3411c5fc45a30faddfb49a039053a05363c8c5281fbfd5fdc23761cadc4`. Repeat needs fresh output and advancing persisted source epoch; replay epoch must match original source, so use a new explicitly separate replay-state fixture for a fresh replay test, never reset production session state.

Real artifacts: `ncnn-run/producer-observations.jsonl`, `ncnn-run/selection.json`, `ncnn-run/assembly-summary.json`; `replay-run/producer-observations.jsonl`, `replay-run/assembly-summary.json`; `application-tests.log`, all under runtime. Summaries contain direct ACK raw arrays and actual app delivery history. No experiment output added to Git.

SHA256 application.py `cb6f90c63316418e6cc1d21735c0a36ef74c12fdb46ad1e2dbb8d9afc3a67234`; assembly.py `9a7fcfdcae4d3a5851272e4b9695dafa8eab2d5e80195348f376511cc6706be2`; NCNN summary `0515a1dacf4de8b9cb7974c382060908d15a4947610ff320b5b0f10f67292d0f`; replay summary `7ac691d93206001686ab784a48a5cdd1f60e682b6005510653e493af98e644ea`; application test log `69868b0285528de105341991e310723df82279d97612e9f687257397d88f554a`. `git diff --check` passed, config snapshot provenance unchanged.

Ready for coordinator source review before task-only Pi staging: required lane files are assembly.py, application.py, observation.py, selected_lock.py, ncnn_adapter.py, live_stream.py, mjpeg_parts.py. passthrough.py/fake_blocking_inference.py are not required for runtime direct packets. Coordinator provides separately reviewed common Controller module path. Future stream CLI remains the explicit command in prior assembly report with fresh epoch/output/session state and renewed lease, but now takes direct delivery automatically. No staging/device run executed here. Residuals: live assembly timing/drop behavior, persisted-state custody, authenticated exposure clock and independent safety/range, identity robustness and external process-death motor watchdog; no live safety/motion readiness claim.
