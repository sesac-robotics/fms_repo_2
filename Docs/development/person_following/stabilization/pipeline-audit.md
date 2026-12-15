# Person following pipeline audit (Stage A)

Baseline: `5d6709e00957f82a202fabc7991e39141be48806`. Scope: source inspection of the existing PyTorch person-following path, with no service, camera, robot, GPU, or model invocation. Findings below are source-verified unless explicitly marked as unexecuted reproduction. No source or configuration was changed.

## Flow and controller boundary

`api.py:98-155` creates one `Service` with a shared `Models` instance and at most four `Session` objects; `Models.detect` and `Models.encode` serialize shared inference using `Models.lock` (`pipeline.py:34-72`). Each session owns a worker thread, `pipeline_lock`, video source, tracker, target, fusion state, and latest observation (`session.py:13-47,84-117`). The worker reads a `Frame`, calls `Following.process`, then stores telemetry and preview (`session.py:144-186`). `Video` reads offline frames in order (`video.py:23-45`); `LatestVideo` replaces a single live slot (`video.py:48-104`); `RosVideo` pairs ROS inputs before emitting frames (`ros_source.py:105-162`); `FusionVideo` adds timestamp matching (`sensor_fusion/fusion.py:446-473`).

`Following.process` detects, checks the reviewed seed on its exact frame, gates OSNet crops, updates Deep OC-SORT once, then asks `Target.step` for the lock decision (`pipeline.py:113-171,238-252`; `reid_policy.py:80-119`; `experiments/reid/target_tracking/pipeline.py:91-107`). Geometry and LiDAR fusion fill observation fields (`pipeline.py:283-375`; `sensor_fusion/fusion.py:307-443`). `Session.snapshot` updates age and stop state for transport consumers (`session.py:274-382`). The API serves this observation through latest and WebSocket endpoints (`api.py:312-375`).

The contract is observational. `control.py:11-55` produces readiness and `ALIGN`/`REDUCE_DISTANCE`/`HOLD`/`STOP` intent; it has no motor publisher. The example `ObservationWatchdog` checks robot ID, strictly new frame, ROS source, tracking, valid fused distance and bearing, capture time, and its own deadline before returning an intent (`experiments/person_following/control_interface/controller_guard.py:8-59`). The schema requires `control_input_valid=true` to imply current tracking, fused distance, and `stale=false` (`target_information.schema.json:658-709`). Actual Controller obstacle checks, velocity limits, and ROS wiring are outside this source audit; no robot access was used.

## Findings

### 1. Stale fused observation retains a tracking identity label (confirmed source defect)

`pipeline.py:275-282` sets `identity_state="TRACKING"` and `locked_track_id` on a valid frame. On expiry, `session.py:301-309` changes `target_state` to `LOST`, `target_visible` to false, and clears current geometry, but does not update `identity_state` or `locked_track_id`. `session.py:364-373` then logs the stale identity as tracking. `control.py:19-39` and `session.py:337-356` still force controller readiness to STOP, so this is a telemetry, incident-log, and operator-state inconsistency rather than evidence of a motor command. A consumer using `identity_state` alone can mistake expired lock evidence for a live lock.

Minimal deterministic CPU reproduction in a prepared source runtime (run from the prepared output directory with the prescribed interpreter and `PYTHONPATH`):

```python
from collections import deque
from threading import Condition
from time import monotonic
from person_following.session import Session

s = object.__new__(Session)  # no worker or source is opened
s.condition = Condition()
s.source = {"mode": "mjpeg_lidar"}
s.cfg = {"spatial": {"max_data_age_s": .5, "lidar": {"max_sensor_age_s": .25},
                     "desired_distance_m": 1., "alignment_deadband_deg": 5., "distance_deadband_m": .1}}
s.last_capture = monotonic() - 1
s.fusion_max_camera_age_s = .5
s.fusion_max_scan_age_s = .25
s.video = None
s.play, s.stopped, s.error, s.end = False, False, None, False
s.revision = 0
s.source_frames = s.source_fps = s.rate = s.jpeg = s.raw_jpeg = None
s.timeline, s.event_log, s.distance_coverage = [], deque(), deque()
s.desired_distance_m = 1.
s.data = dict(frame_index=0, target_state="TRACKING", identity_state="TRACKING",
              locked_track_id=7, target_visible=True, last_seen={"timestamp": 0},
              time_since_last_seen_s=0., distance_valid=True, distance_age_ms=0.,
              control_state="FOLLOW_READY", camera_receive_age_ms=0.,
              camera_capture_age_ms=0., scan_receive_age_ms=0., scan_age_ms=0.,
              observation_evaluated_at=monotonic()-1)
t = s.snapshot()[0]["telemetry"]
assert (t["stale"], t["target_state"], t["control_input_valid"]) == (True, "LOST", False)
assert (t["identity_state"], t["locked_track_id"]) == ("TRACKING", 7)
```

This reproduction was **not executed here** because the prescribed container Python and Docker CLI were unavailable; the conditional branches were checked directly at the cited lines.

Next fix: derive `identity_state` and visible lock fields from the post-expiry target state, and add a CPU session-snapshot test for stale camera and camera disconnect.

### 2. Unexpected worker exception leaves a session without terminal error state (confirmed source defect)

The worker starts at `session.py:46-47`. `Session.run` calls `open`, `read`, `process`, and `store` at `session.py:155-168`, but its only error handler covers `OSError`, `ValueError`, `RuntimeError`, and `ImportError` (`session.py:178-183`). A `KeyError`, `TypeError`, or `AttributeError` in any of those calls propagates out of the thread; `finally` closes video, but `self.error`, `self.end`, and `self.play` retain their prior values (`session.py:184-186`). For offline mode, `snapshot` has no age deadline (`session.py:277-288`), so its last displayed observation can remain apparently current indefinitely. For spatial live modes, the age gate eventually stops readiness, but the API still reports no error.

Minimal deterministic CPU reproduction in the same prepared runtime:

```python
from threading import Condition, Lock
from types import SimpleNamespace
from person_following.session import Session

s = object.__new__(Session)
s.condition, s.pipeline_lock = Condition(), Lock()
s.stopped, s.play, s.steps, s.seek = False, True, 0, None
s.error, s.end, s.source = None, False, {"mode": "offline"}
closed = []
s.open = lambda: SimpleNamespace(read=lambda: object(), close=lambda: closed.append(True))
s.pipeline = SimpleNamespace(process=lambda frame: (_ for _ in ()).throw(KeyError("probe")))
try:
    s.run()
except KeyError as error:
    assert error.args == ("probe",)
else:
    raise AssertionError("worker failure was unexpectedly handled")
assert closed and s.error is None and s.end is False and s.play is True
```

This is an injected fault, not an assertion that a production KeyError was observed. The reproduction was **not executed here** for the same runtime limitation.

Next fix: ensure any worker failure records a bounded, nonsecret error category, disables play, and marks terminal state before closing resources. Test with an injected `KeyError` and check the final snapshot.

### 3. Seed and concurrency checks (no defect confirmed)

The reviewed seed is considered only on its configured frame; ambiguous or weak IoU sets `seed_outcome="unmatched_or_ambiguous"` (`pipeline.py:113-124`). That is conservative and should not be changed without an explicit seed policy. Manual initialization checks the latest sample frame and detection index (`pipeline.py:210-219`), and `Session.initialize` holds `pipeline_lock` through selection and storage (`session.py:188-196`), so the normal processing thread cannot replace the sample during initialization. `Service.add` guards session count and robot-ID uniqueness under `Service.lock` (`api.py:130-155`). Shared inference is serialized, but a slow model can delay other sessions; no latency measurement was made. A future CPU test should exercise paused selection and seek against the same fake frame stream, then a bounded multi-session load test after the deployment version is confirmed.

## Validation and deployment comparison

Read-only checks completed: `git rev-parse HEAD` matched the baseline; `git status --short` was empty before this report; source line inspection and SHA-256 calculation of worktree files succeeded. A local Python launcher was not on PATH. Windows `docker` was not on PATH; the only WSL distribution was `docker-desktop`, whose bundled CLI explicitly rejects invocation from that distribution. No `docker exec`, container mutation, API request, runtime preparation, or Python reproduction was performed. Thus **actual strawberry-ai deployment hashes, runtime dependencies, and whether the deployed files match this baseline remain unverified**. Do not infer deployment parity from the worktree hashes.

Selected worktree SHA-256 values (for a later read-only comparison):

| File under `Servers/AI/person_following/` | SHA-256 |
| --- | --- |
| `api.py` | `ddc79b17e229c56780af32e6fc32d2fcca845dd84c05012ec722a07121e944e8` |
| `session.py` | `423d42c7754bcc4dccc1e1f458bd795db264c1a1822a741a9dd41f2477fbd186` |
| `pipeline.py` | `ef8484f39af10407da965f805435a0f94f52e76717f2fe47d8306889698665a4` |
| `video.py` | `fd247c968ebe25066f4513ef70254abae273e30692727d1d206d9c3647ac751f` |
| `control.py` | `4bb9a639d6a6c31831f28777c317a2b6ed55bfdbfb166c71628d8e4f08af75b9` |
| `detector.py` | `9146e332f6edade199c106f8662300d2947fb0f4eec3d258c1d0c963fb35c888` |
| `sensor_fusion/fusion.py` | `426a6bc55e29f0fde85f1159331b757f48c5e09164a01f8d087607d0b447f816` |
| `config.yaml` | `f5c167f93feae59d861c06433d351bfee7599752a9c53655d95c9112d520aa1b` |
| `control.yaml` | `fc0e955e4e3d1728f318ae29fcdee7ac49e53b48418d20fbac1d22daf3686ec8` |

Next action: on a host with a supported Docker CLI, use read-only `docker exec strawberry-ai sha256sum` for the deployed `api.py`, `session.py`, `pipeline.py`, `video.py`, `control.py`, `detector.py`, fusion module, and selected configs. Resolve the actual deployment paths first; compare against the table, then run the two injected CPU reproductions in a fresh `prepare_runtime.py` output directory with the prescribed container Python and `PYTHONPATH`. Stage B can fix only findings that still apply to the deployed baseline.
