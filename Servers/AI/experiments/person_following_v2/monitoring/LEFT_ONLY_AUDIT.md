# Current left-only observation, no center baseline

User reports marker now LEFT15cm relative to intended initial center, width35cm,
front surface approximately140cm forward. Earlier center UI confirmation timed
out and was NOT persisted. There is NO center dataset. Absolute y, initial center
offset and measurement uncertainty remain unknown. This is not calibration approval.

Await W3 durable operator ROI ACK and actual matched left artifact. Do not open
devices or rerun tests/models from this lane. Audit command after that artifact:

```sh
python -B marker_audit.py --input "$ACTUAL_LEFT_PROJECTION_JSONL" --output "$FRESH_LEFT_AUDIT_JSONL" --x-m 1.40 --width-m .35 --roi "$CONFIRMED_L" "$CONFIRMED_T" "$CONFIRMED_R" "$CONFIRMED_B" --operator-confirmed-roi
```

Deliberately omit --y-m and --coordinate-uncertainty-m. Both serialize null.
Do NOT pass .15 as absolute y or0 as an uncertainty. Current source supports
unknown y and suppresses expected radial range/bearing, y/radial-range/bearing
residuals and measured-left truth accordingly. It still reports observed base
bearing sign and x residual relative to approximate1.40m, not a calibrated error.
The supplied left displacement is context only; it is not input to transformation,
inferred center position or a fabricated baseline.

One left image may show marker pixel side and corresponding projected base ray
sign; report these observations without asserting correctness against unmeasured
absolute lateral ground truth. Operator ROI may include background rays; retain
scan indices and ambiguity. No count threshold or median guarantees marker identity.
Do not claim15cm measured displacement until a durable valid center dataset is
later collected with corresponding ROI and same geometry/time/TF provenance.
Even such comparison has unknown measurement uncertainty unless supplied.

Required left artifact: actual durable ACK containing raw-image ROI and frame ID,
placement label, same-owner frame metadata, matched current local scan/projection
pixel/base pairs, calibration hash, time-match/TF gate outcome, source/manifest
hashes and rollback/cleanup evidence. Failed UI ACK is not a valid observation.
physical_calibration_verified=false and control_readiness=false remain unchanged.
