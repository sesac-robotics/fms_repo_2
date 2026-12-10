# Named executor and two explicit operator phases

W3 is the sole proposed camera+scan executor, using existing
`controller/simultaneous_supervisor.py` and W1 fenced assembly takeover/rollback.
W2 performs numeric audits only. Camera PID18509 restoration is supplied evidence;
the existing supervisor must refresh its rollback snapshot for that current PID
and start time. Do NOT reuse a snapshot of PID16915/17383 or stop by old PID.

Current supplied measurements: width.35m; front face approximately x1.40m from
axle midpoint; intended center, actual center y UNKNOWN. Later intended left
displacement+.15m, not absolute y=.15m unless center y is measured zero. Coordinate
uncertainty UNKNOWN. Nothing here declares exact center or numeric uncertainty.

## Phase CENTER (marker must remain still until coordinator cue)

W3 prepares a fresh manifest, source hashes, existing local ROS config and
`PFV2_SIMULTANEOUS_LOG` path. The reviewed exact existing CLI entry is:

```sh
python3 /home/pinky/pf-v2-controller-1207/simultaneous_supervisor.py --manifest "$FRESH_REVIEWED_MANIFEST"
python3 /home/pinky/pf-v2-controller-1207/simultaneous_supervisor.py --manifest "$FRESH_REVIEWED_MANIFEST" --execute-approved-takeover
```

The staged supervisor path must be confirmed by W3; script is not newly deployed
by W2. Manifest keys: files (path->SHA256), local_config, simultaneous_log,
supervisor (existing W1 fenced supervisor path). Preserve existing bounded
deadline/process-group cleanup and exact camera restoration. No motor node or
command publisher may be introduced. W3 must export existing Calibration.project
numeric points with the MARKER_COMMAND.md schema and matched raw geometry. Current
simultaneous source alone does not prove it exports those projections: confirm
the seam with W3 before execution, rather than inventing exported fields.

Operator must confirm ROI in the actual current raw640x480 image, not person
detector bbox. Minimal unavoidable interaction is one displayed same-owner frame
with raw pixel coordinates and operator-supplied left/top/right/bottom. Existing
optional monitor/overlay may display it without recording; no second HTTP/camera
owner is needed. Capture manifest must identify which frame/placement ROI covers.
If no display/ROI callback exists in W1 wrapper, W3 must add that task-owned
diagnostic export/display hook before final command review. W2 cannot fabricate
an ROI from calibration or marker width.

Because center absolute y is unknown, do NOT run absolute `marker_audit.py --y-m 0`
as measured truth. Export center projected median base position/range and declared
x approximate1.40m, width.35m, actual_y=null, uncertainty=null in phase manifest.
Report coarse forward-range residual relative to approximate x only, labeled not
a measured radial-range error. A projected marker y can be shown without claiming
agreement with exact center ground truth.

## Phase LEFT (no automatic timer-based move)

After W3 reports center acquisition/ROI and completes/restores bounded phase,
coordinator explicitly tells operator to move LEFT. Operator confirms the move
and marker is still; record actual delta if measured, otherwise nominal+.15m
with unknown uncertainty. Only then W3 starts a second fresh fenced phase with
new owner snapshot/manifest/ROI, if coordinator grants that named phase. Neither
CLI nor capture loop sends a move cue, schedules movement or assumes compliance.

Compare LEFT-minus-CENTER observed base y and image/projection direction against
reported left displacement. This relative check avoids inventing center y.
The operator-confirmed marker identity/ROI must be maintained. Sign evidence and
coarse delta residual only; absolute bearing/range error and physical calibration
remain unverified. Approximate x/unknown uncertainty and possible ROI background
contamination prevent readiness claims. If a verified absolute y is later
supplied, use the numeric CLI below with unknown uncertainty omitted:

```sh
python -B marker_audit.py --input "$MATCHED_PROJECTION_JSONL" --output "$FRESH_RESIDUAL_JSONL" --x-m 1.40 --y-m "$ACTUAL_MEASURED_Y" --width-m .35 --roi "$L" "$T" "$R" "$B" --operator-confirmed-roi
```

`coordinate_uncertainty_m` is null when omitted, not zero. Do not pass nominal
center0/left.15 as actual measured absolute coordinates. The CLI reports no
acceptance threshold and physical_calibration_verified=false. It does not grant
camera lease or replace final executor command review.

Required artifacts each phase: takeover/restore manifest and source hashes,
current calibration hash, measured/nominal placement with explicit unknowns,
operator-confirmed ROI+frame ID, raw metadata, matched scan/projection/TF numeric
export, clock/sync gate reasons, no-motion output and cleanup evidence. No video
recording default; no model change or studies, coverage sweep, static enabling,
threshold edits, motors or UART activity.
