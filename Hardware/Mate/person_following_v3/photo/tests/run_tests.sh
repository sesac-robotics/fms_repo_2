#!/bin/bash
# 12-17 user (PURSUE arrival 6 cm -> 3 cm): re-recorded; only the log text "at last-seen point" became "nav2 succeeded (0.06m from point)" (fake Nav2 stops at 6 cm), commands identical.
# tests/golden.sha256, re-recorded 12-15 (photo stop 22 cm; fms+ = fake FM server, --fms); 12-17 six scenarios re-recorded: only the "search R" log text became "search R then L (did not move)".
# tests/golden.sha256, re-recorded 12-15 (photo stop 22 cm; fms+ = fake FM server, --fms).
# Same hash = same commands, terminal lines and CSV, frame by frame.
#   bash tests/run_tests.sh            needs python with numpy + opencv (PY=... to choose)
cd "$(dirname "$0")/.."
PY=${PY:-python3}
fail=0
while read -r hash sc; do
  got=$($PY tests/sim_world.py . "$sc" 2>/dev/null | sha256sum | cut -d' ' -f1)
  if [ "$got" = "$hash" ]; then echo "ok    $sc"; else echo "FAIL  $sc"; fail=1; fi
done < tests/golden.sha256
$PY tests/test_fms_link.py >/dev/null && echo "ok    fms_link" || { echo "FAIL  fms_link"; fail=1; }
$PY tests/test_team_nav2.py 2>/dev/null && echo "ok    team_nav2" || { echo "FAIL  team_nav2"; fail=1; }
"$PY" tests/test_follow_options.py && echo "ok    follow_options" || { echo "FAIL  follow_options"; fail=1; }
[ $fail = 0 ] && echo "all passed" || { echo "some failed"; exit 1; }
