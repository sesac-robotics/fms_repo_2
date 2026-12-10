# Existing local fusion route, actual W3 evidence

`range_route.ExistingFusionRoute(fusion, calibration_manifest)` accepts an
already-created persistent `person_following.sensor_fusion.fusion.Fusion` and
does not instantiate its network input wrapper. Call
`observe(frame, capture_metadata, bbox, rival_boxes, track_id,
physical_calibration_verified=False)` with the existing local frame/scan buffer.
The frame must satisfy the existing Fusion frame contract: `.image`, `.arrival`
local monotonic seconds, `.timestamp`, and metadata capture_ns/clock_domain/
receive_ns/frame_id/camera_stream_epoch with independently validated clock basis.
Do not adapt raw sensor time to capture_ns by relabeling its domain.

Concrete route: audit exact geometry manifest -> require verified physical
calibration -> existing Fusion.match(frame) -> require current matching scan and
camera_from_scan/base_from_scan -> existing Fusion.evaluate(frame, box, rivals,
track_id, matched) -> accept only sensor_sync_valid and no fusion_reason with
finite forward confirmed position -> range=hypot(base_x,base_y),
bearing=atan2(base_y,base_x). All existing matching, age, ambiguity, confirmation
and continuity rules remain in Fusion. No thresholds are supplied by this lane.
Static fallback is rejected at adapter construction. Result is diagnostic only,
motion_authority=false even when an association exists. No target means no range.

The route is executable source calling the existing implementation, but not
device-validated with W1 current targets. Installed source domain evidence,
exact actual image geometry and physical calibration are still required; false
verification flags cannot be manufactured from the existence of TF or hashes.

## Actual W3 artifact audit

`python -B range_route.py --tf-evidence tf-evidence.json --sha256 f8b5f7d9bbfc03f3c668fcb26b6a844dfc5d2a7fdd5fcab6062299144b7f23e7`

Executed against the actual exported evidence. Lookup target base_link/source
rplidar_link gives rotation yaw pi, translation[-.017,0,.097]. Lookup target
base_link/source front_camera_link gives identity rotation and[.035,0,.0374].
Rigid composition inverse(base_from_camera) @ base_from_scan yields
camera_from_scan translation[-.052,0,.0596] and the same yaw-pi rotation.
Tiny quaternion-derived sine1.224646799e-16 is preserved. Optical conversion is
the existing scan.py matrix: right=-camera_y, down=-camera_z, forward=camera_x.
No historical rounded .060 z value is silently substituted for actual .0596.

This is recorded static runtime TF evidence with stamp0. The artifact explicitly
sets physical_calibration_verified=false. These matrices are reported for audit,
NOT installed as current TF and NOT enabled as mate1 candidate static extrinsic.
No transform/range is invented. A current scan must carry its current verified TF.

Actual torqueoff-decisions JSONL and other evidence hashes were independently
matched to W3 report.90 unique scan stamps were extracted;88 have coverage true under unchanged6deg
gap rule, measured gaps2.00278..4.50626deg, timestamp-to-receipt92.25..105.85ms.
This supports present path-input availability, not current target association
or permanent coverage in another scene. There were zero observations.

Motor health reports300 valid feedback samples, torqueOFF/no-motion. Final
registers present raw1 is NOT exact zero. Final real odom linear_x
.000623446970547m/s, angular_z .012974962967rad/s and wheel velocity
[.0239808239224,0]rad/s are retained, not rewritten as standstill. Active watchdog
was not tested; decision artifact says watchdog evidence unavailable. No torque
or serial use was performed in this audit.

W1 direct raw manifest and installed sensor timestamp domain/semantics evidence
are not yet supplied. Continue using log_audit.py and FUSION_AUDIT.md contract
when supplied; no missing physical/clock evidence is inferred from TF. No extra
coverage/model studies or live device access are necessary for this source audit.
