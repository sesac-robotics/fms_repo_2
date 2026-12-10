# Exact retrieved owner and bounded header conversion

Coordinator supplied current-owner evidence: PID 5220, cwd `/home/pinky`,
executable `/usr/bin/python3.12`, script
`/home/pinky/person_following/camera/camera_stream_app.py`.
Retrieved bytes independently hashed here:
`96b2b740b7db0a2b0b2dd314988d8c5730f3b104ccaea93cfa2f8a3ba3bce885`.
This dispatch read the retrieved file only; no Pi or camera connection occurred.
Process continuity/current owner after coordinator observation is not reverified.

The source computes `stamp = SensorTimestamp + offset`, where offset is sampled
realtime minus the midpoint of a BOOTTIME sandwich. It samples before and inside
the request, rejects sandwich widths above 2 ms and offset shifts above 5 ms,
and rejects nonincreasing SensorTimestamp. MJPEG drops raw SensorTimestamp,
both clock samples, bracket width and sensor uncertainty; headers expose only
frame ID, mapped realtime and domain. The 2 ms/5 ms rejection limits do not prove
a per-frame exposure uncertainty bound. No exposure semantics have been verified.

## Concrete local conversion

```python
from header_mapping import LocalHeaderMapper, RealtimeBracket
import time

mapper = LocalHeaderMapper(same_pi_clock_verified=True)
# Create once per verified owner session; never reset on a regressed packet.
before = RealtimeBracket.sample()  # before local acquisition begins
# existing owner supplies headers associated with this exact frame
after = RealtimeBracket.sample()   # at the local decision boundary
decision_ns = time.monotonic_ns()
diagnostic = mapper.map(headers, before, after, decision_ns)
```

Run `python -B -m unittest -v test_header_mapping test_timestamps`.
This is optional local diagnostic instrumentation, not a new HTTP client in the
follow runtime. The follow loop uses directly attached same-owner metadata.
Windows/server/SSH reception does not satisfy `same_pi_clock_verified`.

For samples (M0,R,M1), local MONOTONIC-minus-REALTIME lies in [M0-R,M1-R].
The adapter checks width, order and overlap of acquisition/decision endpoint
offset intervals, rejects timestamps outside that window and requires increasing
frame ID and stamp. It returns the union-envelope converted interval and
decision-minus-header-age interval. Endpoint overlap cannot rule out an
intervening transient step; same-host clock continuity is a required assumption.
Use brackets covering actual frame acquisition, not an arbitrary old baseline;
queued older headers may be rejected. Rejection never affects follow control.

`local_mapping_width_ns` is only conversion width of the reported realtime
header. `sensor_mapping_uncertainty_ns`, `total_uncertainty_ns` and
`exposure_latency_ns` remain null even on successful conversion. Header age is
not exposure-to-decision latency. Missing headers remain unknown. Camera source
signing, if enabled, does not by itself validate physical exposure semantics.

## Minimal task-owned same-owner replacement option (not deployed)

After a separate coordinator-approved ownership handoff, a task-owned copy of
the exact hashed script could replace its capture owner, never run concurrently.
No switching, editing, restart or camera opening is done in this task. Preserve
the original owner script and rollback command; confirm the old owner released
the device before the copy opens Picamera2. No robot/control changes are needed.

Preserve the exact camera configuration from the retrieved file: main size
640x480, RGB888, hflip=1, vflip=1, queue=False, JPEG quality85. Preserve existing
capture validation (2 ms,5 ms), frame sequence, latest-only publication, signing
configuration and300 ms emission freshness. Do not guess lens/intrinsic/extrinsic,
exposure, frame-rate or control defaults: record `camera_configuration()` and
actual request metadata/control values during the later authorized handoff and
compare them against the old owner's recorded configuration. This file alone
contains no intrinsic/extrinsic calibration or explicit exposure/FPS settings.

At that copy's existing `captured_request`, retain an immutable record attached
to the exact array: owner session/boot ID, frame sequence, raw SensorTimestamp,
sensor clock assertion, raw metadata ExposureTime/FrameDuration when available,
camera geometry/transform and configuration hash, before/after BOOTTIME and
REALTIME sandwich samples including widths. Add local MONOTONIC sandwiches
around BOOTTIME reads and the existing local control decision timestamp, not a
network receipt. Missing fields stay null with reason; exposure start/end/row
semantics and sensor uncertainty require independent evidence. Carry this record
unchanged through local YOLO26n NCNN and control decision. Offer a diagnostic
afterward to the drop-only monitoring slot. Raw arrays/control decisions never
depend on monitoring success or any remote service. A saturated or disconnected
monitor has no retry loop or backpressure into camera/inference/follow.

Required later validation: ownership/config comparison; same-frame identity;
missing/regressed metadata; wide samples and realtime steps/suspend; optional
consumer loss/contention; bounded local timestamp interval with a separately
validated sensor bound. No actual exposure latency is claimed by CPU tests.
