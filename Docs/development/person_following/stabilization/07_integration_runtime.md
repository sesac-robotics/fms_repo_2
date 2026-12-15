# Stage C integration and runtime

The pending Session patch passed the three lifecycle regressions and the four spatial tests. A remaining API defect reproduced in the baseline, patched and staged deployment runtimes. When a paused live preview expires or its camera epoch changes, `/latest` marks the observation stale, but `/target` still accepts the exact frame and detection index of that sample. The deployed following protocol separately rejected a synthetic start request that reused a track ID from an older lock generation.

## Baseline and deployment comparison

The coordinator checkout at `<WORKSPACE>/fms_repo_2` and worker worktree at `<WORKSPACE>/orca_workspace/fms_repo_2/stab-runtime` both reported `5d6709e00957f82a202fabc7991e39141be48806`. The worker worktree was clean before this report. I reviewed the coordinator’s pending `session.py`, lifecycle tests and `test_fusion.py` diff alongside the environment audit, pipeline audit, Session stabilization and PF-01 reports. The prepared shared runtimes used the committed `Following` and `Target`. PF-01 adds a private track association check to initialization, which addresses missing associations. The Stage C stale-selection fixture provided a private association, so missing association was outside the reproduced case.

I compared prepared baseline source to the reported deployment directory `/tmp/phase12-worker-ai` using SHA-256 after normalizing CRLF to LF. This corroborates disk differences from `00_environment_audit.md`. The comparison covered disk files only. I did not inspect the running process or contact its service.

| Files | Disk comparison and implication |
| --- | --- |
| `api.py`, `session.py` | Different. The deployed API adds `/follow-input` and `/following`, a per-session operator sequence and fields for robot status reports. A target reset increments `follow_lock_generation` and queues a stop. Start uses the latest reported robot instance, status within 0.5 s, ready and unarmed state, caller sequence, and matching current track ID and lock generation. A new reported robot instance or a non-start playback command in the live session can issue a stop. |
| `sensor_fusion/mjpeg.py` | Different. Deployed MJPEG copies `X-Capture-Signature` into frame metadata; deployed Session carries it into `/follow-input`. |
| `monitor.html`, `monitor.js` | Different. Deployed monitor exposes following controls and polls status. |
| `sensor_fusion/vision_safety.py`, `sensor_fusion/path_safety.py` | Vision safety differs and path safety is deployed-only. The deployment API fixture supplied synthetic vision-safety output, so the results apply to transport and request validation. |
| `video.py`, `control.py`, `pipeline.py`, `sensor_fusion/fusion.py` | Normalized hashes matched the committed baseline. The prepared default settings loaded every-frame Re-ID and Deep OC-SORT, while the environment audit reports Hybrid Re-ID for deployment. |

For the main compared files, the normalized hashes were `ddc79b17e229…` vs `4c81eee499e9…` for API, `423d42c7754b…` vs `1d578cfe791d…` for Session and `2a981c2888f7…` vs `be735ce7e0c8…` for MJPEG. The staged pending Session file had SHA-256 `d9dfdb415d5c9b84b3bea5e0047478c2fcae0fe10186bab4520440dadbf80247`, and the copied Session regression file had SHA-256 `e09f73e7097dc49e993d9baf93e2555c8ace5814704a0f78aa52debba6b1b6e4`.

## Camera lifecycle and stale selection

- `Session` starts a sleeping worker and opens the source lazily when a start, step or seek wakes it. `pipeline_lock` covers open, read, processing, storage and target selection or reset. Pause and stop signal the Session; a camera thread that has already started runs until its source closes. USB/RTSP uses OpenCV with a single-slot application buffer. An OpenCV buffer size request is advisory at the backend. Offline input stays sequential, and seek reopens it and replays up to the requested frame.
- `TimestampedVideo` also uses one unread slot. It drops older unread frames, rejects duplicate sequences or capture timestamps, drops the slot on disconnection and retries. A reconnect can reset the sender sequence while the consumer frame index keeps increasing. The connection epoch changes on the first accepted frame on the new stream. `Fusion.evaluate` resets scan association on epoch change, and `Session.camera_disconnected` invalidates observations from a previous epoch. The camera-thread handler covers anticipated transport and parser exceptions. An unexpected exception escaping that thread can bypass its final `ended` update, which the Session worker error wrapper does not directly catch. This last path was source-reviewed only.
- The pending patch catches Session worker failures, records their exception type, wakes waiters, clears queued work and expires existing telemetry. It closes the prior video once on the failed-reopen path. For expired telemetry, it clears current identity evidence and selection candidates while retaining the historical `locked_track_id`. The snapshot still exposes the prior preview bytes until another preview, reset or session removal. WebSocket emits freshness changes even if the Session revision is unchanged.
- `Session.initialize` checks stopped, playing, pipeline availability and, with the patch, worker error. `Following.initialize` checks that the request names the current sample, that no target is locked and that the detection is an eligible candidate. Those checks cover a replaced sample or a reset before the next processed frame. Freshness and camera epoch are evaluated in `snapshot`, and `POST /target` can still act on the last processed sample when those display conditions have failed. The request carries a frame and detection index without a preview generation. Offline reopen can reuse frame indices; delayed same-index requests across seeks remain a source-level gap. The deployed `lock_generation` instead protects the following start handshake, and is absent from target-selection requests.

## Offline results

All tests used `strawberry-ai` with `/usr/bin/python` 3.12.3 in the named task-owned runtime directories. The recorded UTC times are container wall-clock times. Configuration and disk hashes were checked at `2026-12-05T02:41:21.944906+00:00`. The focused camera and API fixtures first passed between `02:42:22Z` and `02:44:25Z` on that date. The API fixture injected 2 s of receive and capture age against a 0.5 s fixture limit and changed synthetic camera epochs directly. Session age propagation and WebSocket scheduling use local monotonic time. MJPEG sender capture and local receive metadata use Unix realtime nanoseconds, while receive gaps use local monotonic time. Fusion’s capture-age path uses a robot realtime estimate or verified system realtime. Clock alignment between machines remains unverified.

| Check | Observed result |
| --- | --- |
| Baseline Session and spatial suite | Four passed, two failed and one errored across seven tests. Stale identity remained `TRACKING`, failed reopen closed twice, and injected `KeyError` escaped the worker. |
| Patched Session and spatial suite | Seven passed. Stale telemetry showed `LOST` with the historical ID retained. The offline worker fault became terminal, and failed reopen closed the prior source once. |
| Baseline full fusion suite | Module discovery failed because `experiments.sensor_fusion.follow_command_dry_run` was missing. |
| Patched full fusion suite in the isolated runtime | Three passed, one skipped for the missing dry-run conversion, and 21 errored because the ignored device-local `person_following/sensor_fusion/mate1.yaml` was absent. The applicable `ControlTests` passed, including camera and scan disconnection and the ROS-only watchdog rejecting MJPEG/LiDAR. No device configuration was copied or substituted. The broader result reported in `06_runtime_stabilization.md` used a different source environment. |
| Two existing camera-only tests | Both passed. I assigned `case.now = time_ns()` instead of running the unrelated calibration-dependent `SyncTests.setUp`. The tests covered legacy and timestamped multipart, rejection of an old capture on reconnect, acceptance of a reset sender sequence and advancement to camera epoch 2. |
| Separate latest-slot fixture | Passed. Three synthetic captures filled one unread slot. Read returned frame 2 with two overwrites, a subsequent stopped read did not replay it, and `close()` joined the mocked camera thread. |
| HTTP selection, all three runtimes | Fresh exact frame returned `200`. A different frame, another selection while locked and the old frame immediately after reset returned `409`. After reset, `/preview` returned `204`. The expired paused preview and the old-epoch preview both returned `200` from `/target` despite `stale=true`. With the pending patch both cases also returned `initialization_available=false`. Baseline and staged deployment still advertised initialization for the expired paused preview. |
| WebSocket disconnect transition, all three runtimes | Sent `stale=true`, `target_state=LOST`, historical ID 7 and `control_status=STOP` at unchanged revision 8. The pending patch exported `identity_state=LOST`; baseline and staged deployment exported `TRACKING`. |
| Staged deployment `/follow-input` and `/following` | Shared runtimes returned `404` for `/follow-input`. The staged API returned the synthetic capture signature and incremented generation after reset. With track ID 7 reused, it returned `409` for an older reported lock generation and `409` for an older operator sequence. Current generation and sequence passed (`200`) with synthetic ready status. A pause produced an in-memory stop with a newer sequence. No robot client was present. |

The in-process HTTP/WS fixture used FastAPI `TestClient`, a `Session` with its worker construction mocked, the real `Following.initialize` checks, and supplied frames and detections. It stubbed result assembly, reset of the private target and deployed vision-safety data. The initial fixture lacked the normal `stale` field and hit a `KeyError`; after adding it, the first WebSocket invocation hit the local-host check because `TestClient` defaulted to `testserver`. The successful runs used `ws://localhost`. Python audit hooks rejected socket connects, binds and DNS in the API and isolated camera-test runs. The single-slot fixture mocked both MJPEG network entry points. No camera, robot, production API, GPU, downloads, installs, network configuration or safety conditions were used or changed.

## Reproduction and provenance

The mounted worker source was `/workspace/orca_workspace/fms_repo_2/stab-runtime`. Both dependency directories in `PYTHONPATH` existed. I invoked the following commands from PowerShell with the Docker CLI available via escalation. The variables below identify the exact runtimes and shared execution flags.

```powershell
$source = '/workspace/orca_workspace/fms_repo_2/stab-runtime'
$coord = '<WORKSPACE>/fms_repo_2'
$base = '/tmp/fms-dev/stage-c-a2e933d4-base'
$fixed = '/tmp/fms-dev/stage-c-a2e933d4-session'
$deployment = '/tmp/fms-dev/stage-c-a2e933d4-deploy-contract'
$containerEnv = @('-e','PYTHONDONTWRITEBYTECODE=1','-e','CUDA_VISIBLE_DEVICES=-1',
  '-e','PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime',
  '-e','HF_HUB_OFFLINE=1','-e','YOLO_OFFLINE=true','-e','YOLO_AUTOINSTALL=false')
foreach ($run in $base,$fixed,$deployment) {
    docker exec @containerEnv strawberry-ai /usr/bin/python -B "$source/tools/dev/prepare_runtime.py" --source $source --run $run
}
$test = 'experiments/person_following/control_interface/test_session_lifecycle.py'
docker cp "$coord/Servers/AI/person_following/session.py" "strawberry-ai:$fixed/person_following/session.py"
foreach ($run in $base,$fixed) {
    docker cp "$coord/Servers/AI/$test" "strawberry-ai:$run/$test"
    docker exec @containerEnv -e YOLO_CONFIG_DIR=$run/yolo -w $run strawberry-ai /usr/bin/python -B -m unittest discover -v -s experiments/person_following/control_interface -p 'test_*.py'
}
$fusion = 'experiments/sensor_fusion/test_fusion.py'
docker cp "$coord/Servers/AI/$fusion" "strawberry-ai:$fixed/$fusion"
foreach ($run in $base,$fixed) {
    docker exec @containerEnv -e YOLO_CONFIG_DIR=$run/yolo -w $run strawberry-ai /usr/bin/python -B -m unittest discover -v -s experiments/sensor_fusion -p test_fusion.py
}
foreach ($name in 'api.py','session.py','sensor_fusion/mjpeg.py') {
    docker exec strawberry-ai cp "/tmp/phase12-worker-ai/person_following/$name" "$deployment/person_following/$name"
}
foreach ($run in $base,$fixed,$deployment) {
    docker exec @containerEnv -e YOLO_CONFIG_DIR=$run/yolo -w $run strawberry-ai /usr/bin/timeout 25 /usr/bin/python -B "$fixed/api_probe.py"
}
```

The API fixture originally ran from stdin and was then saved to `$fixed/api_probe.py`. Direct runs of the saved script in all three runtimes reproduced the same results between `02:46:14Z` and `02:46:18Z`. Its SHA-256 is `7e4bd8ed8f2274cc5da2ca772f7b4cccc821113c0e63a53d9d61c9f479609075`. The camera-only probes ran from stdin via `docker exec -i` and `/usr/bin/timeout 20 /usr/bin/python -B -` for the existing tests and `/usr/bin/timeout 15 /usr/bin/python -B -` for the slot test. The latter patched `urlopen` and `parts`, emitted indices 0 through 2 before the first `read()` and then signalled stop. The `unittest` discovery runs used the actual tests as staged. The patched fusion test file SHA-256 was `94fc57d6a1510b328bfc6c5de811de5d5365fe5c1eb5d6b135b14661a0eb2692`.

The helper preserved the three configuration snapshots and the CSV seed and linked existing resources. All three `snapshot_manifest.json` files had SHA-256 `51733c6239cd3fc04fdb546e9dc747cc85935ad16d6a7f2534d1920a8160893f` and listed the following source paths under `/root/fms_repo_2/Servers/AI/results`.

| Historical source | SHA-256 |
| --- | --- |
| `reid/event_driven/final_config.yaml` | `12aa0956987d384baa8775f3a8a33f7c6656cb53579fe42f1e57c71e244452c7` |
| `reid/recovery_optimization/selected_config.yaml` | `a99d7435dc1d0be46c6941d1cf0b4dcd53e941ba970b436cb4efa4b6051d73b4` |
| `tracking/tuning/final_optimization/final_configs/deepocsort.yaml` | `24344feb0dd41c486263c370fd380ca06eb16eadb9288f564c53c57c0bbcbd4b` |
| `reid/target_tracking/runs/20261128T143437985633Z/inputs/target_initialization.csv` | `3fb9eeee5fdb192f5306b2ac5fe52f934d85ec1c88a0e15e9c998ec94749bc19` |

## Remaining gaps and changed files

The stale target-selection requests remain open. Deployment porting needs to account for the extra snapshot return shape, signature propagation and reset generation. Hardware capture buffering and shutdown, transport stalls, end-to-end clock alignment, robot acknowledgment and motor behavior were outside the fixtures. The full isolated sensor suite remains blocked by the device-local configuration and the separate dry-run module. This worktree changed only `Docs/development/person_following/stabilization/07_integration_runtime.md`. Reviewed source overlays, the API fixture and other outputs are under the task-owned `/tmp/fms-dev` directories. No commit or push was made.
