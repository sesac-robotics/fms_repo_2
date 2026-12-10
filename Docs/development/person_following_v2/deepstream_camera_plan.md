# CPU-only persistent camera receive and return preparation

HEAD fb70200f2a965238a62d039d1b4358c381df21d7. No Pi/camera/serial/GPU access,
no external HTTP requests or operational server changes in this task. Only task-owned
source staged to fms-deepstream-probe:/tmp/pfv2-camera-cpu-1207/task-source for CPU
tests. Command: `docker exec -w /tmp/pfv2-camera-cpu-1207/task-source -e PYTHONDONTWRITEBYTECODE=1 fms-deepstream-probe /usr/bin/python3 -m unittest -q test_camera_receive test_push test_session`.
Eleven tests passed, including timestamped/legacy multipart, malformed/oversize input,
redirect rejection and 10000 cross-thread offers with 9999 replacements. No local
live listener or camera client was started; parser tests use BytesIO and socketpair
transport tests do not open a network port.

camera_receive.py implements one persistent MJPEG request, urllib transfer-chunking
support, bounded multipart/JPEG parsing, one immutable frame slot and coalesced
cross-thread event notification. No HTTP polling or automatic reconnect. FrameSlot
is the explicit inference handoff seam; current runnable mode emits INVALID receipt
observations only, with null target/range/bearing. It does not pretend to run live
NvDCF. Persistent v1 return uses existing latest-only writer and a task TCP connection.
observation_receive.py accepts exactly one loopback connection with explicit source
and epoch, records common-harness JSONL and invalidates on expiration/disconnect.

Existing camera source examined read-only:
Servers/AI/person_following/camera/camera_stream_app.py. /video_feed emits
X-Frame-ID, X-Capture-Timestamp-Ns and X-Clock-Domain=unix_realtime_ns. Source computes
timestamp from Picamera2 SensorTimestamp plus sampled CLOCK_BOOTTIME/realtime offset.
This is source-code evidence, not proof that the operating stream is that version
or that sensor exposure semantics/cross-machine synchronization have been verified.
Optional capture signatures are not validated by this diagnostic client, so it never
grants origin trust or readiness. Reported metadata is preserved with
exposure_provenance_verified=false and synchronization_uncertainty_ns=null.
Legacy output without timestamps remains unknown, never relabeled as sensor capture.
Receiver arrival monotonic timestamp is separate. v1 clock is camera-reported:<origin>:
unix_realtime_ns, not a verified mapped domain. Sensor capture E2E remains N/A.

Endpoint status: coordinator documents authorized Pinky host 192.0.2.10, but this
worktree contains only streams.example.yaml, whose 127.0.0.1:5000/video_feed is an
example. Actual operating camera origin/port is not verified here. Do not guess
192.0.2.10:5000 or use a production AI session endpoint as a camera substitute.
Coordinator must provide the existing approved camera URL and verify routing from
the isolated container after allocation. No endpoint discovery request was sent to Pi.

Network plan: existing Pinky MJPEG output -> single authorized HTTP connection to
isolated host-side receiver -> bounded JPEG/provenance frame slot -> task inference
seam -> single persistent loopback v1 connection -> diagnostic no-motion sink. No
Pi consumer/control listener, firewall change, server outage, production socket or
SSH tunnel is needed for this initial receive/return trial. Actual observation return
to a Pi consumer, if requested later, requires separately verified task endpoint and
controller binding; it is not established by the loopback diagnostic.

Prepared commands (NOT RUN; allocation and actual URL required). Stage current lane
files in /tmp/pfv2-camera-cpu-1207/task-source. Coordinator supplies exact CAMERA_URL
and CAMERA_ORIGIN in the container environment, with origin equal host[:port] from
the approved URL. Use a fresh task-owned /tmp/pfv2-camera-live-<unique> directory;
below `trial1` must not already exist. Loopback listener binds only if explicit port
19641 is unused; binding fails rather than evicting an owner. Never use 18766.

```sh
mkdir -p /tmp/pfv2-camera-live-trial1
# Terminal A, task receiver (fresh persistent source state means expected epoch 1):
PYTHONDONTWRITEBYTECODE=1 timeout 20s /usr/bin/python3 /tmp/pfv2-camera-cpu-1207/task-source/observation_receive.py --port 19641 --source deepstream-camera-receipt --expected-epoch 1 --output /tmp/pfv2-camera-live-trial1/return --seconds 15
# Terminal B, only after explicit camera allocation and approved URL/origin supplied:
PYTHONDONTWRITEBYTECODE=1 timeout 15s /usr/bin/python3 /tmp/pfv2-camera-cpu-1207/task-source/camera_receive.py --camera-url "$CAMERA_URL" --allowed-camera-origin "$CAMERA_ORIGIN" --return-host 127.0.0.1 --return-port 19641 --session-state /tmp/pfv2-camera-live-trial1/epoch --output /tmp/pfv2-camera-live-trial1/camera --seconds 10 --frames 100
```

Every later same-source restart retains epoch counter and increments receiver's
explicit expected epoch; no epoch reset. Use fresh output paths. Maximum 100 frames
or 10 seconds, client socket read timeout 1 second and observation idle expiry 0.5
seconds. Existing server/camera keeps running; closing our response closes only our
subscriber. Outputs: camera_provenance.jsonl and summary.json on client;
return.jsonl (message/received_ns/now_ns) and summary.json on receiver.

Fault injection, after reviewing first trial: repeat with fresh output directories
and next persisted epoch, add `--disconnect-after 10` to receiver to abort only the
task return connection; verify invalidation and source stops its subscriber.
Another short trial may use receiver `--pause-ms 1000` (bounded 0..2000) to pause
only task socket reading. Record receive delay, replacements and writer timeout;
do not assert a backpressure timeout must occur for 100 tiny receipts because kernel
buffers may absorb them. Do not change routes, firewall, camera service or operating
AI stream to simulate network outage. Existing CPU tests already verify blocked
writer timeout and capacity-one replacement independently.

If operating stream lacks source timestamps, retain unknown capture in initial trial.
Task-owned source option: separate Pi Picamera2 publisher using captured_request
SensorTimestamp/explicit clock samples and per-frame headers, or a task-owned relay
that preserves existing verified headers (relay arrival is never exposure). A second
direct Picamera2 owner cannot safely share an already owned camera: it requires an
explicit resource-switch decision, named current owner, rollback and a separate
camera lease after W1. No switching, restarting or deploying camera app is authorized
or performed here. Current repository camera app is not deployed by this work.

Live NvDCF integration remains a separate GPU+camera allocation task: associate each
FrameSlot input's source epoch/frame ID/capture metadata with appsrc input buffer PTS,
retain mapping through detector/tracker callback and recover it by source/frame/PTS.
Drop/epoch/geometry changes invalidate mapping and lock. Current offline SDK runner
accepts file uridecodebin only and does not yet implement that appsrc feed. Thus this
is a concrete camera receive/invalid-observation return probe, not live inference
parity or live motion readiness. Hardware-stop/watchdog/motor-zero verification by
authorized hardware QA remains required before any controller actuation; this probe
has no serial/motor output path or independent safety evidence.

Recorded tail analysis (CPU only, existing run5): tail_breakdown.py reads preserved
raw SDK/receive records, no inference rerun. Only frames 0,1,2,3 exceed 100 ms:
decode-output-to-receiver 600.583,601.600,609.393,611.552 ms. For frames 0..2 tracker
residence is 424.459,423.210,428.189 ms; frame 3 tracker is 13.468 ms but inference
residence 576.814 ms, consistent with queued startup effects rather than network
handoff alone. Source cannot isolate internal TensorRT initialization beyond probes.
Frames 8..10 are about 93..97 ms. After first30 (270 frames), decode-output-to-receiver
P50/P95/P99/max = 11.403/20.308/21.691/22.368 ms. Full-run P99 remains 600.593 ms;
post-startup view is supplementary, not a replacement for full-run statistics.
Artifact: .agent-runs/pfv2-deepstream-1207c/run5/tail_breakdown.json.
