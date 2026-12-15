# Local range route and fenced simultaneous source closure

Read W2 actual_tf_range_route_audit.md/RANGE_ROUTE.md/range_route.py and W3 torqueoff_actual.md/simultaneous_hook.md/ros_local.py/w1_source.py. No device/ROS subscription/model trial, peer edits or staging. Raw439 trial artifacts and hashes remain unchanged. Numeric bearing/range remain gated, no motion permission.

## Actual producer hook

`local_range_hook.py` loads W2 ExistingFusionRoute once by explicit module path, resolving existing sibling dependencies without copying them. It creates persistent existing Fusion, ScanBuffer and RosScans. These are the original local ROS scan/TF subscriptions from person_following.sensor_fusion.scan, not FusionVideo/network wrappers; scan_bridge_url and enabled static fallback are rejected. W3 ros_local uses the same Scan/matrix contracts and current timestamped target_from_source TF lookups. No recorded TF JSON is injected as current evidence. No remote HTTP/WiFi route.

assembly.py now accepts `--range-route-module` and `--local-range-config`. Producer invokes hook beside each selected raw frame, supplies original-image normalized bbox inverted from model letterbox, rival boxes and selected ID. Hook converts to pixel bbox exactly once for existing Fusion, retaining base-frame range=hypot(x,y)/bearing=atan2(y,x) semantics. Full snapshot provenance and exact rejection reason go to local-range-diagnostics.jsonl, never extra v1 fields. Original Fusion thresholds/match/confirmation/ambiguity/continuity algorithms are unchanged. Source cleanup closes local ROS subscriber after raw capture cleanup; no motor imports.

Current raw metadata fails `body_to_optical_flip_crop_calibration_lineage_unverified`; no target gives selected_target_unavailable, absent owned metadata gives owned_raw_metadata_required. Even after lineage is established, validated_fusion_clock must explicitly carry capture_ns/receive_ns/unix_realtime_ns and non-null uncertainty; SensorTimestamp is never relabeled. Missing mapping gives sensor_event_clock_mapping_uncertainty_unverified. Physical calibration false is passed to ExistingFusionRoute. Existing route has no total physical range uncertainty budget: even a future diagnostic association is retained as diagnostic_range_m/bearing only with control range/bearing null and total_physical_range_uncertainty_unverified until reviewed uncertainty evidence exists. No guessed ground plane or arbitrary uncertainty threshold.

Local scan snapshot logs current scan stamp/receive time, frame and current body-camera/base target_from_scan matrices plus representative-time TF lookup basis. Full current scan matching remains in existing buffer/Fusion. It does not claim a newer scan snapshot is the exact matched scan; route returns matching delta/fields separately. No current scans were acquired in this CPU task.

## Body versus optical and remaining physical check

Actual W3 recorded TF: base_from_scan yaw pi translation[-.017,0,.097], base_from_front_camera_link identity translation[.035,0,.0374]. Rigid composition yields front_camera_link_from_scan yaw pi translation[-.052,0,.0596]. These are BODY camera axes x-forward/y-left/z-up, not optical. Existing OPTICAL_FROM_CAMERA explicitly maps right=-body_y, down=-body_z, forward=body_x before projection. Applying yaw pi alone to image rays would be wrong. No rounded .060 substitution.

Raw actual trial was hvflip, ScalerCrop[16,0,2560,1920], RGB888640x480, no software rectification. Actual calibration SHA2567fbf93666c6683c19f678e75baeba689cecf1623a8637b3127bf553468acec48 has no crop/flip/color acquisition lineage. Before numeric geometry: confirm calibration was obtained with this exact sensor/crop/output/flip convention, check a physical known camera-left/right/up/down point and local scan return project consistently through body->optical->distortion->actual image, and establish physical extrinsic error/clock/range uncertainty. If acquisition differs, explicitly calibrated transform/new calibration is needed; never silently flip principal point or guess. W2's manifest audit gates remain authoritative. TF availability alone does not establish this.

## W3 simultaneous hook: preserve original session fence

W3 w1_source.py directly calls assembly.producer and therefore is not the approved execution entrypoint. Added W1 `fenced_local_source.py`, matching W3 `run(offer,closed,stop_event)` protocol. It reads explicit PFV2_PRODUCER_CONFIG, rejects nonraw/unapproved ownership config, holds exclusive flock on the original persistent per-source session-state file, checks/increments supplied epoch before model/capture start, persists fsync, then reuses ONE producer with original selection and stop lifecycle. It offers immutable strict TargetObservation, forwards raw acknowledged packet semantics, logs model/source events and invokes closed in finally. Producer checks external stop_event between frames, then performs normal owned capture/range close. W3 TargetHook timer alone drains/receives/clears common local controller. No second pipeline or direct unfenced producer invocation.

This API does not stop/restore camera itself. Coordinator's already-reviewed external takeover supervisor MUST wrap the whole ROS command, preserve exact original owner snapshot, verify old owner release before source start, and verify all task processes/capture release before exact rollback. W3 source callback currently daemon-threaded; do not rely on its join alone for ownership recovery. External bounded process-group supervision is mandatory. Epoch fence remains held through producer cleanup and closed callback. No device execution claimed here.

## Runnable closure after coordinator config/staging review

Required W1 files: prior raw assembly set plus local_range_hook.py and fenced_local_source.py. W2 separately injected range_route.py/log_audit.py/local_capture.py/timestamps.py, unchanged. W3 ros_local.py/target_hook.py/local_follow and reviewed dependencies, unchanged. Existing person_following Fusion/scan code must be importable locally; no install/global edits. JSON PFV2_PRODUCER_CONFIG is exact existing successful raw config plus fresh epoch/output, range_route_module absolute W2 path, local_range_config absolute reviewed JSON path, replay/video/stream=null. It includes original raw capture approval and actual calibration hash, no copied historical TF.

Local range JSON requires fusion_config (existing profile with local ROS topics, original ages/settings and static disabled), original association dictionary, calibration_sha256, calibration_manifest (unverified until W2 lineage acceptance), physical_calibration_verified=false. These values are explicit reviewed source/config inputs; this task does not fabricate a completed physical manifest. W3 diagnostic-selected.json selection must match source/epoch/target/generation and stop on unknown range/time.

One final command, executed ONLY inside approved exclusive-owner takeover supervisor, source closure not a performed run:

```sh
. /opt/ros/jazzy/setup.bash
. /home/pinky/mate1/install/setup.bash
export ROS_DOMAIN_ID=11 PYTHONDONTWRITEBYTECODE=1
export PFV2_PRODUCER_CONFIG="${REVIEWED_PRODUCER_JSON:?exact raw config with fresh epoch and range hook required}"
export PYTHONPATH="${REVIEWED_W1_SOURCE:?directory containing fenced_local_source.py}:${REVIEWED_W3_SOURCE:?directory containing ros_local.py}:${EXISTING_PERSON_FOLLOWING_ROOT:?existing package parent}:$PYTHONPATH"
timeout --signal=INT --kill-after=2s 35s /home/pinky/pf-v2-ncnn-1207/venv/bin/python "$REVIEWED_W3_SOURCE/ros_local.py" --source-module fenced_local_source --config "${REVIEWED_W3_DIAGNOSTIC_JSON:?matching selected binding required}" --log "${FRESH_DECISION_LOG:?new task log required}" --seconds 30
```

No guessed staging paths or physical config defaults. Coordinator provides those exact reviewed paths; source is executable through existing W3 module loader. Original camera stop/rollback decision and W3 UART ownership remain independent; command never launches motors. No command is authorized by this report itself.

CPU validation: fresh helper runtime `/tmp/fms-dev/v2-local-range-hook`, prescribed existing Python/PYTHONPATH. `python -m unittest -v test_local_range_hook` passed geometry/time/no-target rejection checks without constructing ROS or model. Actual W2 route was inspected and loaded by explicit-path code, not claimed hardware-tested. AST parsed assembly/fenced_local_source/local_range_hook. `git diff --check` passed. No model rerun or extra coverage experiment. Missing physical lineage/uncertainty means exact rejection is expected; this is a runnable gated route, not validated numeric range or live safety acceptance.
