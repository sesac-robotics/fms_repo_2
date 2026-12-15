# Terminal invalidation and timing correction

CPU-only follow-up to independent `../v2-w3/Docs/development/person_following_v2/live_operator_review.md`. No Pi/camera/GPU/serial access, inference, deployment or prior-artifact rewriting. W2 retains its device leases. Baseline remains fb70200f2a965238a62d039d1b4358c381df21d7.

## Implementation for integration

All changes under lane `Servers/AI/experiments/person_following_v2/on_device/`:

- `transport_lifecycle.py`: finish emits a bare v1 status=invalid packet then always invokes downstream disconnect, including if send fails. Terminal packet has no bbox, zero confidence, null range/bearing, advanced packet sequence, explicit local-monotonic-terminal-event clock. Its frame_sequence advances the terminal ordering watermark beyond last received frame; it is explicitly marked in terminal.json as an ordering event, not a captured camera frame. This avoids rejected duplicate frame order and must not be counted as a detector sample.
- `run_live.py` and `run_live_operator.py`: reader finally calls EOF bridge and clears pending slot. Main control loop polls local deadline even when no new frame arrives. Main finally stops/joins reader, appends terminal invalid packet to observations.jsonl and writes terminal.json with reason; downstream cache is cleared regardless of emit success. stop during in-flight inference forces invalid. No new runtime trial occurred, so no claim of a measured injected disconnect.
- `observation.py`: disconnect now physically clears latest; read timeout/backward time clears latest and returns None. Packets arriving after an expired deadline cannot revive session even if no poll occurred. New session still requires strictly advancing trusted epoch binding.
- `ControllerTransport`: bridges any controller exposing disconnect() to transport EOF/process-exit/deadline. Reader end invokes eof(), accepted packet arrivals invoke received(local_monotonic_ns), and every control tick invokes poll(now). EOF must also be wired by the actual process/network supervisor, including SIGKILL where producer finally cannot run. A final wire packet is useful evidence but is not required for clearing. This bridge is lane-local; shared W3 source was not edited. It must wrap the actual W3 Controller during integration.
- `run_selected.py`: adapted disconnected summary to the new None/cache-cleared behavior. Historical selected replay logs are untouched.

Tests cover successful terminal invalidation, failed final send with guaranteed cache clearing, EOF with no final packet, exact deadline boundary/expiration, receiver cache clearing and late arrival rejection. Existing parser/lock/decoder/mailbox tests retained. The W3 Controller was copied read-only into the isolated runtime as peer_controller.py; explicit EOF and deadline tests verified its actual disconnect method clears latest through this bridge. This checks the class interface, not a deployed interprocess supervisor.

## Corrected timing labels and historical evidence

Independent review is correct: old summary ingress_to_observation_ms ended at detector_end_ns, before selection/payload/log work. The measured report's observation-construction description overstated scope. Historical values remain unchanged; relabel them ingress-to-detection-end. The 348 successive associations span 22.339875668 seconds on processed samples, not proven semantic identity across all skipped frames.

Read-only `saved_log_latency.py` derives from all 388 original raw rows:

| Scope | P50 ms | P95 ms | P99 ms |
|---|---:|---:|---:|
| Ingress to detection end | 77.749866 | 93.193259 | 96.051103 |
| Ingress to observation-log stamp | 78.063814 | 93.395240 | 96.466024 |
| Detection end to observation-log stamp | 0.191534 | 0.296933 | 0.500445 |

The saved observation_log_ns is sampled after the observation wire.write call (buffered), before resource sampling and raw-row write. It includes selection, payload construction and observation write-call overhead, not flush/fsync, full raw logging or end-to-end durability. No selection-end timestamp was saved, so selection-only latency cannot be isolated. No actual raw-log-end metric is recoverable; log-stamp is the honest available boundary. New source renames metrics to ingress_to_detection_end_ms and ingress_to_observation_log_stamp_ms, records an actual publish_time_ns after selection, and retains detector_end_ns separately. Summary CPU scope skew noted by QA remains a limitation of the past run; it was not reinterpreted as exact control-loop CPU.

Original raw SHA256 reverified unchanged: `7aff29e311f71f497c66249e2c17be5af8a43c0d52a9c07d79e6df8a6b596562`. Original observations still contain 388 rows with a last valid packet and no historical terminal invalidation. Do not append or manufacture past events; replay must signal EOF to its controller. Original Pi logs not touched and local scratch copies remain under `pi-live-operator`.

## Validation commands and limits

Resolved Docker executable reused, existing strawberry-ai CPU Python with prescribed environment. Ran prepare_runtime from mapped source `/workspace/orca_workspace/fms_repo_2/v2-w1` to fresh `/tmp/fms-dev/v2-terminal-fix`; no shared resource writes. From runtime `experiments/person_following_v2/on_device`, `/usr/bin/python -m unittest -v test_transport_lifecycle test_observation test_selected_lock test_ncnn_adapter test_live_stream` passed 15 tests in 0.037 s. Runtime remains available for review; config snapshot provenance unchanged from earlier reports.

Copied only existing small scratch raw.jsonl with docker cp to `/tmp/fms-dev/v2-terminal-fix/operator-raw.jsonl`; `/usr/bin/python experiments/person_following_v2/on_device/saved_log_latency.py operator-raw.jsonl` printed above metrics and verified input hash. No image/model/data directory copies. Copied W3 controller.py to runtime peer_controller.py and ran stdin Python constructing Controller with zero motion bounds, setting sentinel prior cache, then ControllerTransport.eof()/poll(111) after arrival10 and deadline100; both asserted latest is None. AST parsing checked both live runners and selected runner without executing their top-level camera code. `git diff --check` passed. Subsequent timestamp-label edits require only source parse, not another live run; no lease requested.

Source fingerprints after edits: transport_lifecycle.py SHA256 `109e7962de6bbfe7d300f3795ddbb03ee1d8771295c0d370f4581929ccf2ae41`; observation.py `3646ff97648f635c26c75f2a70df2b15320f65adddd2c26d3bcfb52da115ecaa`; run_live_operator.py `e10f228353550f332d11e8350b889fb9be14ce91f972152c7252c2200bd83c7a`.

Remaining integration requirement: transport supervisor must deliver EOF/process death and schedule poll independent of packet delivery; common controller code needs no readiness grant from this bridge. No real fault injection, sensor timestamp provenance, motion or live rerun was performed in this CPU-only task.
