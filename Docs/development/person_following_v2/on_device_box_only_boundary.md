# W1 box-only producer boundary (2026-12-08)

User stopped camera-LiDAR extrinsic/range/new calibration work. Historical source, raw numerical logs, model assets and DeepStream results remain preserved. No camera, Pi, motor, ROS or AI-server execution; no production YAML/TF/main/push changes.

Changed own lane only: assembly.py, selected_lock.py; added test_box_only.py. Existing persistent NCNN, raw single-owner capture, direct serialized receive_v1, epoch/session fence and capacity-one behavior reused. No new framework or model experiment.

Operational producer rejects nonempty calibration/range_route_module/marker_roi_module config before model/capture start. Historical diagnostic implementations remain on disk, not activated. Final producer explicitly emits range_m=null/bearing_rad=null, no physical distance/bearing/SafetyEvidence from box. Fresh box-only config must omit historical route keys; do not silently reuse calibration-enabled reviewed snapshots.

Selection requires explicit current-frame selection authorization (supplied current bbox or explicitly authorized sole-current-person mode). No valid target before selection. Lock retains integer target_id/generation, never reselects automatically. Multiple plausible overlaps/no candidate/occlusion latch lost. Invalid, nonfinite, edge-clipped boxes/confidence latch invalid; subsequent good boxes cannot revive. An expired/future local ingress also latches invalid for the session. New explicit selection requires a new session/advancing persisted epoch and explicit lock_generation chosen by owner, not reuse of old callbacks. Existing raw producer/receiver validation and application token retirement remain in place.

W2/W3 consume immutable TargetObservation v1 via receive_v1: original decoded-image normalized bbox_xyxy, confidence, source/epoch/sequence/frame_sequence, target_id/lock_generation, valid/lost/invalid. Same generation means continuation only, never permission to resurrect lost. Before selection diagnostic packets remain outside bound operational controller. Invalid/lost clears controller latest, EOF/deadline retires independently; no last valid cache authority.

capture_time_ns is retained for schema compatibility but capture_clock_id explicitly producer-local-ingress-only-not-sensor. It denotes local owned-array receipt/file-read completion, not verified exposure/SensorTimestamp. Actual sensor metadata and unknown mapping remain separate. W2/W3 may use same-Pi local ingress liveness only, never promote it to physical sensor capture trust. No clocks are subtracted across domains. Box center/relative size are dimensionless features derived by W2 controller, not physical bearing or meters.

SelectedLock conservatively invalidates even a malformed/clipped rival detection rather than assuming it cannot overlap. Decoder clamps out-of-frame boxes, hence normalized boundary0/1 is conservatively treated as clipping. No new clearance or safety thresholds introduced. Existing1.0m stop/1.1m resume/300ms timeout/.20m corridor/6deg gap/rotation and loss safety are owned by W2/W3 and untouched.

Verification: HEAD fb70200f2a965238a62d039d1b4358c381df21d7; git diff --check passed; direct branch/source reads verified invalid/lost latch and explicit null geometry. Added three focused CPU cases for multiple candidates, empty/occlusion sticky loss and clipped invalid, including unchanged target/generation. Existing test_selected_lock, test_application_integration direct-receive/retired-token case and test_assembly real recorded-v1 replay are the intended small reproducer, no models required.

Attempted prescribed Docker prepare_runtime at /tmp/fms-dev/v2-box-only-1208 and test command, but Docker Desktop Linux engine named pipe does not exist. No tests ran; no runtime success claimed. Only WindowsApps Python aliases found, not a usable validated interpreter. No Docker restart/recreate/install or alternative Python environment change attempted. Once coordinator restores the authorized existing runtime, run from fresh helper output experiments/person_following_v2/on_device:
python -m unittest -v test_box_only test_selected_lock
python test_application_integration.py --controller-module <actual W3 controller.py path> ApplicationTests.test_direct_receive_ack_without_workers_and_retired_token -v
python test_assembly.py --recorded-v1 /tmp/fms-dev/v2-direct-receive/recorded-v1.jsonl --controller-module <actual W3 controller.py path>
Use prescribed /usr/bin/python, PYTHONDONTWRITEBYTECODE=1 and PYTHONPATH. Current W3 controller interface may change for box control; controller/reference/motor logic is not W1 scope.

Open: execute these small tests when runtime available, W2/W3 acknowledge clock/box/null-geometry boundary, and review explicit reselection UI/session generation. No independent physical trial authorized or requested here.
