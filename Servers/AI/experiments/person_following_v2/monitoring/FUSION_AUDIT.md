# Reuse route and actual-log audit contract

Run pure audit against normalized W1 JSONL, without importing hardware/model code:

```sh
python -B log_audit.py --input normalized-w1.jsonl --evidence installed-source-evidence.json --calibration geometry-manifest.json --output fresh-audit.jsonl
```

Output creation is exclusive; existing artifacts are never overwritten. No W1
log parser aliases or synthesized decision timestamps are guessed. Each input row
must retain `frame_id`, `owner_session`, `sensor_timestamp_ns`, `clock_before`,
`decision_clock_sample`, `decision_monotonic_ns`, `decision_frame_id`,
`decision_owner_session`, and `boot_id`. Clock sample shape is the output of
`local_capture.clocks()`. It must describe the same actual image/decision, not
receipt/inference completion substituted for decision.

Installed-source evidence must supply `installed_source_path`,
`installed_source_sha256`, `sensor_domain=CLOCK_BOOTTIME`, matching `boot_id`,
and independently documented `exposure_semantics` if known. The deployed app's
own timestamp arithmetic is not evidence of sensor domain/exposure semantics.
Without installed evidence, sensor-event mapping remains unverified; even with
domain evidence, physical sensor timestamp accuracy stays unknown and exposure
latency stays null. Clock conversion intervals alone are not exposure guarantees.

Geometry manifest must have `provenance_verified=true`, exact array shape,
pixel format, camera transform, ScalerCrop, software crop/resize/rectification,
and `intrinsics_sha256`, `distortion_sha256`, `coordinate_frame`,
`calibration_source_sha256`, `camera_identity`. The row must carry matching
identity fields plus `geometry`. Explicit null means no transform only when a
verified manifest says so; missing fields are never silently identity transforms.
Unverified or mismatching data grants no range authority. Unknown coordinate
transforms require actual calibration evidence, not changed thresholds.

## Smallest existing direction/range route

1. Reuse `sensor_fusion/fusion.py` Calibration/projection/Fusion with its existing
   timestamp match, calibrated image size, TF, locked-track, cluster/ambiguity,
   continuity and freshness checks. It returns base-frame range `hypot(x,y)` and
   bearing `atan2(y,x)`; do not replace these by optical horizontal angle.
2. If vertical projection does not overlap the target at lidar scan height,
   existing `sensor_fusion/bearing.py` BearingAssociation is already available.
   It undistorts bbox rays and gates angular scan clusters, rivals, discontinuity
   and ambiguity. It still requires verified camera/base-from-scan transforms,
   matching calibration and time. It is not permission to skip those checks.
3. `geometry.Camera.position` can provide calibrated optical bearing from an
   undistorted pixel ray when exact geometry is matched. That is optical bearing,
   not robot-base yaw/range; missing calibration must yield unknown.
4. `geometry.DistanceEstimator` already supports a supplied calibrated ground
   plane. No plane/person-height route is justified by present evidence. Do not
   enable a guessed plane, generic person-height model or monocular metric range.

The legacy `lidar_camera_projection.py` is a stationary overlay test and uses
hardcoded values described there as historical tf2_echo measurements; those are
not current W3 TF evidence and must not be copied into the on-device route.

## TF convention source review

`scan.py` OPTICAL_FROM_CAMERA maps camera-link forward/left/up to optical
right/down/forward: optical=(-camera_y,-camera_z,camera_x).
Fusion requires camera_from_scan and base_from_scan, not their inverses.
LaserScan planar points are `(r*cos(angle), r*sin(angle), 0)` in its frame.
Apply the optical conversion after camera_from_scan. Base bearing is positive
left via atan2(base_y,base_x). Image flips/crop/calibration must agree with the
actual configured camera, so no sign is guessed from an image preview.

Repository URDF supplies nominal joints: base-to-lidar mount translation
(-.017,0,.067), lidar-link extra z .030 and yaw pi; camera mount translation
(.020,0,.0495) with parameterized cam_tilt_deg, camera-link offset
(.015,0,-.0121). These are source definitions, not actual running TF or a derived
verified extrinsic. No numeric composed matrix is supplied by this audit.

Coordinator supplied calibration file identity:
`/home/pinky/person_following/sensor_fusion/camera_calibration.yaml`, SHA256
`7fbf93666c6683c19f678e75baeba689cecf1623a8637b3127bf553468acec48`.
`mate1.yaml` SHA256
`aea9dd0cfed76865f29833997d2a298e4af1c692cb698f1697bda541ad879692`;
candidate static extrinsic is disabled. These hashes identify files, not a proven
intrinsics/flip/crop match or current TF calibration. Do not enable static values.

## Absolutely necessary pending evidence

- W1 exact raw JSONL/manifest paths and hashes, schema, frame/decision association,
  full clock brackets, boot/session ID, actual request camera config/crop/flip,
  array/model preprocessing coordinates, and decision timing scope.
- Installed Picamera/libcamera source/version evidence for SensorTimestamp clock
  domain, event reference and timestamp accuracy; exposure semantics remain unknown
  without that evidence. No device polling is performed by this audit.
- W3 measured actual TF parent/child directions, frame IDs, matrix/quaternion and
  units, timestamp/static scope, and base/scan/camera transform validity. Include
  LaserScan timestamps/domain, angle convention/increment and scan timing limits.
- Match physical camera identity and exact image geometry to calibration. If
  mismatch persists, measure only the missing mount/tilt/crop/calibration fact;
  do not collect a new model benchmark or invent person height/ground plane.

No actual W1 logs or installed semantics source was available at source-review
completion. The helpers report missing/unverified evidence rather than claiming
a field audit. No Pi/camera/UART/GPU lease, production edits or peer edits used.
