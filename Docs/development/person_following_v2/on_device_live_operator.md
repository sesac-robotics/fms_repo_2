# User-present current-frame selection trial

One authorized existing-stream trial completed in 25.0313 seconds. Pi/camera leases released afterward; reader stopped cleanly, no serial access/motor output, no service restart, no global package changes. Camera PID5220 preserved. No images/video recorded, transient frame memory only. Baseline fb70200f2a965238a62d039d1b4358c381df21d7.

Coordinator supplied recent hardware readback torque=0/goal=0 both and confirmed serial free/no motor controller before dispatch. This worker's last-moment /proc process guard (robot_node, motor_node, motor_controller, pinky_motor, dynamixel_controller) found no matching processes and saved `[]`; it is a process-name check, not fresh torque telemetry. Worker never opened serial or changed torque. Existing camera URL on Pi: `http://127.0.0.1:5000/video_feed`.

Unlike the prior fixture trial, no saved bbox was loaded. Selection waited until exactly one person detection appeared in a current frame. User's presence authorized this sole-person selection, but no biometric/human identity inference is claimed. First selection: received-frame sequence 90, local monotonic detector-end 9458707173914 ns; normalized bbox `[0.4553462982,0.1793239594,0.7209947586,0.9926484426]`, target_id=1, lock_generation=1. Initial-selection.json records the exact basis and values. Before selection, multiple candidate detections caused no selection. After selection, association used the existing conservative IoU gates, irrespective of confidence, with sticky loss if multiple plausible overlaps/no match. Additional spatially unrelated detections do not trigger identity replacement; crossing/occlusion identity robustness remains unproven.

## Actual results

388 processed frames, 861 JPEGs received, 472 overwritten capacity-one slots (one final slot unprocessed); frame sequences span 1–859. Processing FPS 15.5006. Detection-positive frames 388; 352 frames had two person candidates and 36 had one (candidate count is not proof of actual people). No lock assigned during initial multi-candidate ambiguity. Counts: 348 valid associated observations, 40 invalid before selection, 0 lost. No sticky loss occurred after selection in this trial. V1 status valid means spatial association in this experiment, never readiness. All 388 raw rows verified linear_mps=0, angular_radps=0, ready=false. Range/bearing unknown null throughout.

| Local timing | P50 ms | P95 ms | P99 ms |
|---|---:|---:|---:|
| Complete JPEG receipt to observation construction | 77.75 | 93.19 | 96.05 |
| Detector preprocess/infer/decode | 61.36 | 63.35 | 64.03 |
| JPEG decode | 2.64 | 3.04 | 3.16 |

Process CPU 186.42% (100%=one core), peak RSS 113556 KiB, max sampled temperature 64.45 C, two NCNN CPU threads. No model load in timed loop, no warmup discard, single run. Per-frame CPU cumulative seconds/RSS/temp and receipt/decode/detector/log timestamps preserved in raw.jsonl. Evidence age uses last positive associated target's ingress time; before selection null, on association refreshed by positive evidence only. Empty detections would invalidate immediately. Sensor exposure E2E remains N/A, stream buffering age unknown; timestamp headers retained as unverified metadata and never subtracted from local monotonic time. This trial confirms live spatial association and safe no-motion logging, not drive readiness or calibrated range.

Reader_error=null, reader_stopped=true. The trial window was 25 seconds plus clean thread join, outer process timeout 30 seconds. No further live trial started or lease assumed retained.

## Commands and artifact paths

`run_live_operator.py` derived from existing bounded live runner, staged with SCP only. Command on Pi task root: `PYTHONDONTWRITEBYTECODE=1 timeout 30 venv/bin/python run_live_operator.py`, existing NCNN task venv/model. It differs by source name, output directory, current-frame sole-person initial selection, motor_node guard and selection log. It does not load operator_fixture.json. Prior conservative-lock/parser/decoder/mailbox unit tests remain unchanged; the new runner was verified by its actual trial and log audit, not claimed unit-tested anew. `git diff --check` passed.

Pi exact artifact root: `/home/pinky/pf-v2-ncnn-1207/results/live-operator-now/`. Local copies for independent QA: `C:/Users/EXAMPLE/AppData/Roaming/orca/chat-scratch/example-session/pi-live-operator/`. Source on Pi `/home/pinky/pf-v2-ncnn-1207/run_live_operator.py`; repository lane `Servers/AI/experiments/person_following_v2/on_device/run_live_operator.py`. All file hashes measured read-only after trial:

| Artifact | SHA256 |
|---|---|
| initial-selection.json | c293e2e3c4f99e7e3900b4995298e5165342e55945ca4456235e2a844cf4599e |
| observations.jsonl | 3503c3411c5fc45a30faddfb49a039053a05363c8c5281fbfd5fdc23761cadc4 |
| process-guard.json | 4f53cda18c2baa0c0354bb5f9a3ecbe5ed12ab4d8e11ba873c2f11161202b945 |
| raw.jsonl | 7aff29e311f71f497c66249e2c17be5af8a43c0d52a9c07d79e6df8a6b596562 |
| summary.json | 6026a5a293d58cd2950c939b33141552dd687c5fe067300c5d1482d1a39634d9 |
| run_live_operator.py | 3f40081749d7d7b3ae06ad4ffb19d81fabd62f1c35de8abc012f31df8c141944 |
| selected_lock.py | 54d0c7c639c8ec14577c3826b4a89f4ae4d7996541ce66f7ec9e9eff3ee88461 |
| ncnn_adapter.py | 420d4dac99a8de772fe45df9779caa5f94fc5d404a251e01e5f37a5d6787c934 |
| observation.py | 6f376d3cb7014f99c673917bd8be6637135d4bd4ba6d82bb0212d01f2d61dfb7 |

Model/checkpoint/wheel provenance unchanged from on_device_measured.md. Raw logs remain untracked task artifacts, no credentials or images included in report. Remaining: independent W3 audit of logs, explicit sensor-clock provenance/uncertainty, labeled identity continuity and range/safety evidence before any motion consideration. No motor authority requested.
