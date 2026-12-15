# Local timestamp diagnostic adapter

No deployment or camera access has been performed. Run synthetic diagnostic:

```sh
python -B timestamps.py
python -B -m unittest -v test_timestamps
```

Only stdlib is required. The default output is unverified with null latency;
synthetic values are not hardware measurements. No model, camera, serial, ROS,
network, SSH, polling, background thread or motor dependency is imported.

## Integration at the existing camera owner

Do not start another Picamera2 instance. An authorized future integration must
pass metadata from the same existing-owner `captured_request()` used for inference.
Keep frame ID and raw `SensorTimestamp` attached to that exact image through the
local YOLO26n NCNN inference and existing control decision. Sample `ClockBracket`
before that request and again immediately before the local decision timestamp.
The existing follow decision is made independently; a diagnostic is computed
afterward and offered to `DropOnlyMonitor.try_offer`. No diagnostic result is a
gate or input to follow control. A separate optional consumer calls `take()`;
slow/disconnected remote monitoring overwrites or drops one record and cannot
wait on remote I/O in the follow loop. Consumer must not mutate offered records.
The diagnostic call itself has ordinary Python scheduling/allocation overhead;
it is not a hard real-time guarantee and is not installed in the operating loop.

For trusted exposure-to-decision bounds the integrator must establish:

- SensorTimestamp is CLOCK_BOOTTIME on the deployed sensor/libcamera version.
- Its exact exposure reference (start/end/first row) and a sensor uncertainty bound.
- Both brackets and decision use one Pi/boot, no intervening suspend/clock-domain
  discontinuity, and the sensor event lies within the sampled interval.
- Frame identity is preserved without replacement/relabeling through the decision.

With those assertions explicitly supplied, the adapter maps BOOTTIME to local
MONOTONIC using sandwich brackets and reports a latency interval, not an invented
point exposure latency. Width includes bracket width and supplied sensor bound.
It rejects disjoint offset intervals and timestamps outside the bracketed window.
Endpoint samples alone cannot prove absence of an intervening transient clock
change; this is an integration assumption, not an authenticated calibration.
No remote clock synchronization is required for this local measurement. Monitor
receipt time is never exposure or control-decision time.

## Source evidence and ownership limit

Repository `Servers/AI/person_following/camera/camera_stream_app.py` opens
Picamera2 in its capture thread, requests queue=False, reads SensorTimestamp
from the same request, samples BOOTTIME/realtime offsets before/after capture,
rejects wide/jumping samples, then publishes only mapped realtime and frame ID.
It does not transmit raw SensorTimestamp, bracket width, exposure semantics or
the local follow-decision timestamp. Existing MJPEG headers cannot establish the
required local exposure-to-control bound alone. Its signature covers robot ID
and mapped timestamp; it does not prove sensor semantics or bracket accuracy.

Repository `camera_publisher.py` captures an array and samples ROS time afterward;
that stamp is not verified exposure time. It also constructs Picamera2, so it
must not be started alongside the existing owner.

Previous coordinator mail named camera PID5220 as preserved. That is historical
mail, not current ownership verification. Exact deployed executable, file path,
file hash and request configuration remain UNKNOWN in this CPU-only dispatch.
No Pi lease was provided; no SSH or device inspection was performed. On a later
authorized read-only lease, coordinator must record owner PID/cmdline/cwd and
deployed script hash and compare it with this repository before any integration.
No camera service edits/restarts or second device owner are proposed here.
