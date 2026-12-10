# Serialized no-motion application boundary

Implemented lane-owned `Servers/AI/experiments/person_following_v2/on_device/application.py`, following independent terminal_integration_review.md. This is a real spawned application/event loop tested with the actual injected common Controller source, not an additional lifecycle helper test. No Pi/camera/GPU/serial access, live inference, deployment, peer edits or past-log changes. W2 device leases untouched. Baseline fb70200f2a965238a62d039d1b4358c381df21d7.

## Application ownership and protocol

`launch_app(controller_path, inference_path, timeout_ns)` starts a spawned application process and returns its process/control Pipe. The application loads Controller/NoMotionSink from the explicit controller source path. Inference module exports `infer(job) -> v1 JSON string`; it is loaded only in a separate spawned worker process, never in the controller event loop. No import of live benchmark entrypoints occurs. All controller receive/disconnect, binding/session retirement, result delivery, watchdog and snapshots occur on the same owning event loop. No inference/reader thread mutates controller state.

Trusted local control commands are open(binding), submit(job), eof, snapshot, kill_worker (diagnostic), shutdown. open binds exact source, integer epoch, target ID and lock generation, requiring increasing epoch per source during the app lifetime. It creates a fresh common Controller and a fresh internal callback token. Internal UUID is not the v1 epoch. Retired callbacks cannot match the current token even if their wire fields appear valid. Wire source/epoch/identity/generation/order are checked before downstream receive under the event-loop serialization. JSON results capped at 8192 characters before sending and again before parsing. Multiprocessing Pipe serialization makes jobs/snapshots private copies.

One active inference job per session, one overwriteable pending job. The event loop polls every 5 ms and checks a monotonic arrival deadline before delivery and on all iterations without new data. Expiration at `age >= deadline` retires the session and clears common Controller.latest. An old late arrival cannot refresh the deadline after retirement. Producer EOF is an explicit out-of-band control command. Worker death/kill before returning a result is detected from actual Pipe EOF/OSError, not a final invalid packet. A normal one-job inference completion is not confused with producer stream EOF. Closing the application control Pipe also disconnects and cleans up workers. All workers are terminated/joined in application finally.

The parent handles queued control messages before queued inference callbacks, so EOF/rebind wins at a shared dispatch boundary; the token check then rejects any stale callback. No separate received() callback can be ignored after raw controller mutation: checks and controller receive are one application operation. The watchdog lives in the application process, separate from the inference process/GIL; a blocked inference cannot prevent timer scheduling. This is ordinary OS scheduling, not a real-time safety guarantee.

Controller is constructed with zero proposal bounds, no trusted sensor mapping and no SafetyEvidence; common intent remains zero. Actual injected NoMotionSink emits zero and app fails closed if its protocol returns anything else. No robot interface or actuation imports are present. Controller.latest may contain a diagnostic accepted packet before expiry, but that is never readiness or motion authority.

## Bounded integration evidence

`test_application_integration.py` launches the application with copied actual W3 controller.py and separate `fake_blocking_inference.py`; the latter holds its own GIL in a busy loop or returns a packet. Tests exercise real child processes/IPC rather than directly invoking helper methods. Final run: four integration tests passed in 1.126 seconds:

- With actual common Controller.latest populated, launch one-second busy inference. Independent watchdog clears latest at 100.140479 ms after delivery for configured 100 ms TTL while worker is still running. CPU-test scheduling assertion is <250 ms; this bound is not a validated robot threshold.
- Kill the active inference worker before any result/final packet; real channel EOF retires cache (`worker_eof`). Rebind new epoch, populate cache, then explicit producer EOF also clears cache (`transport_eof`).
- Keep old epoch inference busy 0.4 s, retire its producer, bind a new epoch/controller and deliver a new result. Old result eventually arrives and is rejected by its token; no old-token delivery occurred. New session expired independently while waiting. Exact event timestamps/tokens saved in test log.
- Queue three jobs while first inference is busy; pending capacity-one overwrites job 2. Actual delivered sequences are `[1,3]`. All collected NoMotionSink outputs across tests are `[0.0,0.0]`.

Earlier focused run before final payload/EOF hardening also passed; final log below is authoritative. No broad inference/model/device experiments were rerun.

## Exact runnable command and artifacts

Prepared inside existing strawberry-ai with `/usr/bin/python`, `PYTHONDONTWRITEBYTECODE=1`, prescribed `PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime`. Runtime helper source `/workspace/orca_workspace/fms_repo_2/v2-w1`, fresh run `/tmp/fms-dev/v2-application-boundary`. Read-only peer source `/workspace/orca_workspace/fms_repo_2/v2-w3/Servers/AI/experiments/person_following_v2/controller/controller.py` copied explicitly to runtime `peer_controller.py`; peer repository untouched. Resource snapshots/provenance unchanged from prior reports, no shared links written.

From `/tmp/fms-dev/v2-application-boundary/experiments/person_following_v2/on_device`:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/mate1-phase9-api-deps:/root/fms_repo_2/Servers/AI/results/person_following/phase6/runtime /usr/bin/python test_application_integration.py --controller-module /tmp/fms-dev/v2-application-boundary/peer_controller.py -v
```

Full final stdout/stderr: `/tmp/fms-dev/v2-application-boundary/application-test-final.log`. App source SHA256 `6daa4b7b27e92f481e1dd6f78d81c6e3c1f6d7e4fa74d716912c2784ad7b38c1`; copied actual Controller `44bd2f524528c3757f52a08612db55352d845667eef06e8a0646e0fa6d34b9f9`; final log `098681ae9c2ff9b0cac2e2c00b9154ceb10a3019981c266eea9ad2b7213f2841`. `git diff --check` passed. Original measured live logs remain unchanged.

## Residual blockers

No live producer is wired to this application, no NCNN execution is performed by its fake inference fixture, and no deployment/integration acceptance is claimed. Future integration supplies an explicit real inference module and producer's EOF/process supervisor, authenticates/restores per-source epoch fence after application restart, supplies operator binding and handles arrival versus sensor freshness separately. The local control Pipe is trusted bounded diagnostic traffic; this is not a hardened network service. The injected Controller/NoMotionSink must satisfy the inspected nonblocking protocol; arbitrary plugin code blocking the owner event loop is outside this test. OS process scheduling starvation and parent process death need an external supervisor and existing independent motor watchdog, not reliance on this Python timer.

Spawn-per-job is intentionally minimal CPU test/application wiring, not a performance-optimized persistent NCNN worker. Retired in-flight workers may complete while fenced (needed to exercise delayed callbacks); they are cleaned on app shutdown, but production reuse requires bounded session/job resource supervision. Trusted epoch persistence/exclusive producer ownership remains caller-provided. Sensor clock provenance/uncertainty, range, independent fresh safety, human identity continuity and original motor gates remain unestablished. No motion readiness, sensor E2E or live fault safety claim follows from these tests.
