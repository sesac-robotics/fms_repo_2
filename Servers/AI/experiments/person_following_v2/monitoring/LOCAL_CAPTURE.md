# Runnable task-owned capture producer (not deployed)

`python -B local_capture.py --seconds 10 --frames 100 --confirm-exclusive-owner`

This explicitly opens ONE Picamera2 owner, captures at most the supplied duration
or frame count, prints final diagnostic metadata and closes it. The flag is an
operator assertion, not an ownership detector or permission grant. Do not run
this command until coordinator takeover approval and old-owner release evidence.
Module import opens nothing; CLI parsing and Picamera2/libcamera imports occur
only on an explicit produce/main call. Stdlib fake-camera tests require no devices.

`LocalCapture.latest` is the concrete in-process, nonblocking capacity-one queue
for a persistent NCNN consumer. A slow consumer loses older frames. Arrays are
owned copies taken inside the same `captured_request` as metadata. No JPEG,
network serialization, SSH/WiFi or AI server is involved. NCNN model loading
stays with the existing persistent local producer and is not repeated per frame.

Integration seam, after approved owner replacement, in the existing local process:

```python
from threading import Thread
from local_capture import LocalCapture, clocks, event_bounds
import time

capture = LocalCapture()
thread = Thread(target=capture.produce, args=(30,), daemon=False)
thread.start()
try:
    while thread.is_alive():
        frame = capture.latest.take()
        if frame is None:
            time.sleep(.001)
            continue
        # existing persistent NCNN inference(frame.image), then existing decision
        sample = clocks()
        decision_ns = time.monotonic_ns()  # place exactly at actual decision boundary
        diagnostic = event_bounds(frame.metadata['sensor_timestamp_ns'],
            frame.metadata['clock_before'], sample, decision_ns,
            domain_verified=False)  # only true after independent domain evidence
        # optional drop-only monitoring offer; never use diagnostic as control input
finally:
    capture.stop.set()
    thread.join()
```

This seam does not implement or change NCNN, controller decisions, safety gates
or robot commands. Consumer must append its own crop/resize/rectification matrix
and output coordinate convention to provenance before calibrated interpretation.
Do not replace missing calibration with identity/default parameters.

Schema v1 `CapturedFrame.metadata`: owner_session, frame_id, raw
sensor_timestamp_ns, sensor_clock, sensor_domain_verified=false,
exposure_semantics=unknown, nullable ExposureTime/FrameDuration in microseconds,
complete request_metadata, three clock sandwiches, sensor_uncertainty_ns=null,
requested settings, actual camera configuration, array-copy ownership, receive
monotonic timestamp, and geometry including actual shape, format, camera flips,
ScalerCrop, nullable software crop/resize/rectification/intrinsics/extrinsics.
Metadata is attached to that exact image, never to a later replacement frame.
Object metadata must be treated as immutable by consumer; it is not JSON-encoded
on the handoff. CLI serialization uses string fallback only for final diagnostics.

Requested settings match inspected source: 640x480 RGB888, hflip/vflip1,
queue=False. Same capture validation rejects nonincreasing sensor values,
BOOTTIME sandwich widths>2ms and realtime offset changes>5ms. JPEG85 and300ms
HTTP freshness belong to the old app's optional MJPEG path; raw local capture
does not encode JPEG or expose HTTP. No exposure/FPS/lens/calibration controls
are guessed. Runtime actual configuration and ScalerCrop are retained.

Clock sandwiches retain MONOTONIC endpoints enclosing BOOTTIME endpoints and a
REALTIME sample. `event_bounds` requires explicit verified sensor BOOTTIME domain,
rejects wide/nonoverlapping mapping intervals and out-of-window events. Its
interval bounds conversion of a REPORTED sensor timestamp only; unknown sensor
timestamp accuracy remains null, so total physical event uncertainty is unknown.
Exposure semantics are never inferred from ExposureTime, frame duration or the
SensorTimestamp name. A domain check and validated sensor timestamp accuracy
are required for physical sensor-event latency; exposure-start/end/row timing
requires further evidence. Endpoint continuity checks cannot prove absence of
transient clock changes. No measured hardware latency is claimed here.

## Exact future takeover/rollback gate

1. Coordinator, not this source, grants one camera owner lease and records live
   owner PID/cmdline/cwd, script hash, actual camera config/controls and launch
   environment securely (no secret values in reports). Expected retrieved script
   hash is96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885;
   historical owner PID5220 must be reverified rather than reused blindly.
2. Coordinator approves stopping only that verified camera owner, preserves its
   exact original launch command/environment for rollback, and verifies device
   release. Never terminate arbitrary Pi/Pinky/robot processes or open a second
   camera to test availability.
3. Stage this task-owned source separately without editing the deployed script.
   Launch the above explicit bounded CLI only after the old owner is confirmed
   stopped; compare actual configuration/crop/transform with recorded baseline.
4. On completion/error, this producer stops camera and exits its owner context.
   Coordinator verifies task owner/device release, then restarts the preserved
   original owner by its recorded exact launch command and verifies its original
   source hash/config. No concurrent ownership and no guessed rollback command.

These are future coordinator actions, not an authorization or performed switch.
