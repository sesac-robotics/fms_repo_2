# Existing-owner wrapper diagnostic hookup

No new capture owner is supplied or started. W1's existing takeover wrapper owns
capture and lifecycle; its local scan/Fusion integration exports the following
small numeric JSONL only, using existing `Calibration.project` output:

```json
{"frame_id":"SESSION:FRAME","scan_stamp_ns":"ACTUAL_STAMP","image_size":[640,480],"calibration_sha256":"ACTUAL_HASH","sensor_sync_valid":true,"current_tf_verified":true,"projected_points":[{"scan_index":12,"pixel":[300,240],"base_xy_m":[1.5,0]}]}
```

Numbers above show schema only, never actual observations. Preserve frame/scan
identity, actual array/crop/flip metadata, timing match diagnostics and TF hash in
the wrapper manifest. `current_tf_verified` means transform direction/time passed
existing gates, not physical calibration. Export pixel/base pairs with identical
row indices from existing Projection; do not recompute an alternate transform.
Existing overlay display can draw those exact pixels plus operator ROI; do not
record images by default. No automatic bbox generation or target association is
performed here. The operator supplies ROI for the visible marker in raw pixels.

After coordinator reviews and executes the existing W1 bounded single-owner
wrapper with the arranged marker, audit each center/left placement separately:

```sh
python -B marker_audit.py --input "$MATCHED_PROJECTION_JSONL" --output "$FRESH_RESIDUAL_JSONL" --x-m "$MEASURED_AXLE_X_M" --y-m "$MEASURED_AXLE_Y_M" --width-m "$MEASURED_MARKER_WIDTH_M" --coordinate-uncertainty-m "$MEASURED_COORDINATE_UNCERTAINTY_M" --roi "$ROI_LEFT" "$ROI_TOP" "$ROI_RIGHT" "$ROI_BOTTOM" --operator-confirmed-roi
```

All shell variables must be actual supplied measurements, not defaults. Forward
x and left-positive y are measured from axle midpoint/base origin whose agreement
must be confirmed in the manifest; do not silently equate axle and arbitrary TF
origin. Board width is retained as measured context, not person height or a scale
fit. A visible board with occlusion/background contamination must be reported;
ROI median scan rays alone do not establish physical target identity.

CLI fails if current synchronization/TF gates fail, ROI is outside the image,
provenance is missing or measurements invalid. It produces residual/sign evidence
only, with physical_calibration_verified=false, no threshold, no readiness. It
does not inflate coordinate uncertainty into a validated camera/lidar error bound.
Center and left check can reject gross sign/projection mistakes but cannot prove
full-FOV intrinsic validity. Existing calibration/TF/static configuration unchanged.
No device or optional network activity is performed by this CLI.
