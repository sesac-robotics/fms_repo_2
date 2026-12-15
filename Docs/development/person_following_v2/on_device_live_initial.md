# Initial existing-stream trial

Coordinator granted exclusive camera stream/Pi CPU lease after its read-only XL330 stop verification. Worker did not access serial, ROS actions, motors, direct hardware camera or restart any service. Existing stream `http://127.0.0.1:5000/video_feed` was consumed on Pi. Camera process PID5220 remained `python3 -B -m person_following.camera.camera_stream_app` after trial. Both Pi and camera leases released via task-update after log collection. Baseline HEAD remains fb70200f2a965238a62d039d1b4358c381df21d7.

Before start, `ps -eo pid,comm,args` showed no robot_node/motor controller. A running wtools.py rec process was inspected read-only: its rec mode records ROS joint_states and does not access serial; it was preserved. Existing bringup, robot_state_publisher, joint_state_publisher, LiDAR, battery, camera and bridge processes were preserved. run_live.py additionally inspected /proc cmdlines immediately before subscribing and aborted on robot_node/motor-controller tokens; process-guard.json was `[]`. This process-name guard is bounded evidence, not proof against an unknown controller name. Hardware torque-off evidence remains coordinator-supplied, not worker measurement: both torque64=0/goal104=0/watchdog98=0; present128 ID1=1/ID2=0, so do not claim both exact zero.

## Measured result

One trial, 25.0235 seconds, 385 processed frames, 860 complete JPEGs received, 474 overwritten capacity-one slots. One unprocessed final frame accounts for the remaining count. Processing rate 15.3855 FPS. CPU 186.09% with one core=100%; peak RSS 112960 KiB; max sampled temperature 66.1 C. Two NCNN threads, detector-only, no model/tracker sweep. No warmup exclusion, no confidence interval.

| Local timing | P50 ms | P95 ms | P99 ms |
|---|---:|---:|---:|
| Complete JPEG receipt to detector-end/observation construction | 78.16 | 93.14 | 95.20 |
| JPEG decode | 2.62 | 2.97 | 3.11 |
| Detector preprocess/infer/decode | 61.85 | 64.08 | 65.20 |

No person detections in any processed frame: valid=0, lost=0, invalid=385. Explicit offline bbox/ID fixture was supplied unattended, but never yielded an associated target, and no target was fabricated. All raw rows record linear_mps=0, angular_radps=0, ready=false. Range/bearing remain null in v1 packets. Last-positive-associated ingress time and evidence age remain null because there was never a positive association; empty detections produce invalid immediately. This is a no-person detector/invalidity trial, not live person-following validation.

Reader disconnected cleanly (`reader_error=null`, `reader_stopped=true`). No live images/video were saved; only timestamps/detection/resource/observation logs. No readiness or motion authority was exposed.

## Timing provenance

Raw rows record complete JPEG receipt, decode start/end, detector end, observation-log monotonic timestamps, source headers, cumulative process CPU seconds, process peak RSS, temperature and detections/status. Receipt is after complete compressed payload, before decoding; slot overwrites occur on compressed frames before consumer decoding. These arrays allow ingress queueing/decode/inference/logging analysis. Summary ingress latency ends at detector-end/observation construction, excluding final JSON log write; raw observation_log_ns includes construction. Source capture header is retained separately, never subtracted from monotonic ingress.

Actual stream headers included content-length, x-frame-id, x-capture-timestamp-ns, x-clock-domain=unix_realtime_ns, and x-capture-signature. Headers prove advertised metadata exists, not verified exposure clock/uncertainty/signature provenance. No camera signing key was read. The deployed process name matches the camera module, but no deployed-source hash, synchronization uncertainty, sensor-to-realtime bracket measurements or signature verification was performed in this trial. Therefore sensor capture E2E and buffered source age remain N/A. v1 capture_clock_id explicitly labels `pi-local-monotonic-ingress-only`; its capture_time_ns is ingress, not sensor exposure. Higher-level consumer must preserve this scope and must not interpret an ingress clock as camera freshness.

## Commands, artifacts and handoff

`run_live.py` staged alone with SCP to `/home/pinky/pf-v2-ncnn-1207`, using existing task-owned venv/model/fixture/source from offline tasks. Command: `cd /home/pinky/pf-v2-ncnn-1207; PYTHONDONTWRITEBYTECODE=1 timeout 30 venv/bin/python run_live.py`. Script bounds stream window to 25 s, joins reader up to 2.5 s, no reconnect. SSH/SCP key and BatchMode/ConnectTimeout unchanged from previous reports. No package changes in this phase. `git diff --check` passed. Ten earlier offline protocol/selection/decoder/mailbox tests passed; no network simulation is claimed as live validation. The real trial itself exercised the content-length multipart path.

Real Pi artifact root `/home/pinky/pf-v2-ncnn-1207/results/live-initial/`; files below also copied to `C:/Users/EXAMPLE/AppData/Roaming/orca/chat-scratch/example-session/pi-results/` for W3 read-only QA. Summary.json in that local folder is the live summary; earlier selected-summary.json remains separately named. No experiment outputs staged in Git.

| Artifact | SHA256 |
|---|---|
| raw.jsonl | 01f89763cc4c2bef1f1b2bad63cb09d850314b5f4df996f4e00f9d752b52ceda |
| observations.jsonl | 9b356a00eee2efd8c27bc3cd34f7fdcfd9d4ce4a7300e7b8fc8708385d9b53d7 |
| summary.json | 21301e800393a4e19c4518a363e9c5a14c9669ffab7824304098c6d92b1eef97 |
| process-guard.json | 4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945 |
| run_live.py | 6aaf4578785abaecd4ca6ffc2c47808565d587500aaecdb9fc00540b511df855 |
| ncnn_adapter.py | 420d4dac99a8de772fe45df9779caa5f94fc5d404a251e01e5f37a5d6787c934 |
| observation.py | 6f376d3cb7014f99c673917bd8be6637135d4bd4ba6d82bb0212d01f2d61dfb7 |
| selected_lock.py | 54d0c7c639c8ec14577c3826b4a89f4ae4d7996541ce66f7ec9e9eff3ee88461 |
| operator_fixture.json | 62bc4e5252d4df934ac5d2e94849a2b8457dda4d3009a127e022afba5cbfc3a4 |

Next person-association validation requires coordinator-arranged operator presence and an explicitly selected current-frame bbox under a renewed exclusive lease. No further trial is running or assumed authorized. Independent W3 QA can inspect offline selected and live invalid logs without opening camera/serial. No motor permission requested.
