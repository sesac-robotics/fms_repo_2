# Calibration lineage and minimal alignment gate

Bounded read-only search: repository Docs, Servers/AI and tools Python/Markdown/
YAML/JSON plus W1 development reports and supplied task calibration/raw artifacts.
No matching calibration creation manifest, chessboard/Charuco acquisition source,
sensor-crop history or physical extrinsic validation record was found. Existing
experiments/person_following/calibrate.py fits bbox-size distance curves; it is
not intrinsic calibration lineage and is not used as a substitute.

| Stage | Actual evidence | Match / missing evidence |
|---|---|---|
| Calibration identity | actual-pi-calibration.yaml hash7fbf93666c6683c19f678e75baeba689cecf1623a8637b3127bf553468acec48, mate1_front_camera | Exact file verified; physical sensor serial and creation session absent |
| Intrinsics |640x480, fx586.3418000554759 fy587.8739790918117 cx311.45744625483076 cy262.43959932732633, plumb_bob five coefficients | Dimensions match only; original capture crop/flip missing |
| Calibrated rectification | YAML R identity, P contains K | Does not prove acquisition frames were rectified or raw; do not reinterpret D or rectify twice |
| Actual capture |640x480 RGB888 hvflip, ScalerCrop[16,0,2560,1920], sensor output640x480, array480x640x3 | All439 rows same; calibration crop/flip lineage absent |
| Consumer |No software crop/resize/rectification;320 detector letterbox inverted to raw bbox | Hardware channel-order not verified; no K rescale needed merely for internal detector tensor |
| Camera body TF | W3 base_from_camera identity rotation, translation[.035,0,.0374] | Runtime lookup only, physical mount verification absent |
| Scan TF | W3 base_from_scan yawpi translation[-.017,0,.097] | Runtime evidence; candidate static fallback disabled |
| Body-to-optical | Existing OPTICAL_FROM_CAMERA maps(x,y,z)->(-y,-z,x) | Must apply once before K/D; body TF is not optical TF |
| Optical ray to base | Current base_from_camera rotation applied to optical-to-body ray | Optical atan(x/z) positive right differs from positive-left base yaw; actual flipped-pixel calibration must first be established |
| Range | Existing projection/association with current local scan | No simultaneous W1 image/W3 scan pair; no valid range in current artifacts |

No numeric intrinsic/extrinsic/crop replacements are proposed. Distortion values
remain in original file; no device-local YAML is copied into tracked source.
Matching640x480 resolution and identity rectification matrix alone are inadequate.

## One bounded arranged alignment observation

Request coordinator lease for ONE <=30sec no-motion camera+local-scan diagnostic
using the existing approved single-owner takeover/rollback, no motor/serial
owner. One operator places one clearly identifiable rigid vertical marker with
known width crossing lidar scan height, on an unobstructed measured base-frame
location (distance and lateral offset measured with uncertainty). The operator
stands clear of the marker rays and remains the only person; do not use assumed
person height/foot position as metric ground truth.

Record a short center placement then one known LEFT placement at the SAME marked
distance during that single bounded session. Center checks gross projection/range;
left breaks mirror-sign ambiguity that center alone cannot resolve. Use measured
marker coordinates in base frame, not distance from an unspecified camera face.
No broad multi-pose calibration sweep is requested. Stationary robot is an
arrangement instruction, not a claim of exact measured standstill; retain actual
odom if available and stop if motion invalidates time alignment.

For each placement, retain explicit marker bbox/corners or manually confirmed
image ROI, exact raw geometry metadata, current timestamp-matched LaserScan
rays with their frame/time/increment, current camera/base-from-scan TF, K/D hash,
and existing synchronization/age/ambiguity outcomes. Use existing
Calibration.project and optical conversion once; show projected lidar pixels
over raw image and corresponding base-frame rays/marker coordinates. Existing
projection diagnostics already supply pixels/counts: no new overlay algorithm
is needed. Display only by default; retain small numeric diagnostics/manifest,
no image/video recording unless separately selected/authorized.

Require the observed left marker to map to positive base bearing and matching
image side under the actual calibrated flipped-image convention. Compare marker
projected position, matched lidar range and measured marker coordinates with
uncertainty bounds from the measuring tool and existing acceptance rules; do not
invent a tolerance to declare pass. If original calibration has no uncertainty
or residual acceptance specification, report residuals and sign only, keep
physical-calibration verification false, and ask coordinator to approve the
application's error budget before readiness. A coarse one-marker check can
falsify mirror/TF errors; it does NOT establish full-FOV intrinsic calibration.

Only after geometry/time evidence passes may ExistingFusionRoute consume current
person bbox and current local scan under unchanged confirmation/ambiguity gates.
Angular BearingAssociation remains existing fallback if scan-plane vertical bbox
overlap is absent; not a way around geometry/TF/time validation. Ground plane,
person-height range, static enabling and new model experiments remain excluded.

No device action was performed. Camera restored PID17383 is coordinator evidence,
not permission for a second owner. Trusted sensor exposure timing remains unknown;
alignment must use explicit supported clock matching or report time uncertainty.

Coordinator followup: measured arrangement not yet supplied; no devices opened.
Implemented monitoring/marker_audit.py and MARKER_COMMAND.md for existing W1
single-owner wrapper export from Calibration.project (numeric pixel/base pairs).
Explicit measured x/y/width/uncertainty and operator ROI required; gate rejection
for missing current TF/time/provenance; residuals only, no calibration/readiness
or fabricated bbox/threshold. Actual field invocation pending arrangement.
No further CPU/model/calibration sweeps performed; CLI source not field validated.
