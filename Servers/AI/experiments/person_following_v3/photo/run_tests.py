#!/usr/bin/env python3
"""Run the released photo-follow code with simulated inputs; never connects to ROS."""

import hashlib
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REL_PHOTO = Path("Hardware/Mate/person_following_v3/photo")
ROOT = next((parent for parent in HERE.parents if (parent / REL_PHOTO / "main.py").is_file()), None)
PHOTO = ROOT / REL_PHOTO if ROOT is not None else None
CHECKS = ("test_follow_options.py", "test_team_nav2.py", "test_fms_link.py")


def main():
    if PHOTO is None:
        sys.exit(f"Photo-follow sources not found in parent checkout: {REL_PHOTO}")
    try:
        import cv2  # noqa: F401
        import numpy  # noqa: F401
    except ImportError as exc:
        sys.exit(f"{exc}\nInstall {HERE.relative_to(ROOT)}/requirements.txt first.")

    env = dict(os.environ, PYTHONPATH=str(PHOTO), PYTHONHASHSEED="0", PYTHONDONTWRITEBYTECODE="1")
    for override in ("SIM_ARGS", "FMS_LAT"):
        env.pop(override, None)
    scenarios = [line.split() for line in (HERE / "golden.sha256").read_text().splitlines() if line.strip()]
    if len(scenarios) != 23 or len({case for _, case in scenarios}) != len(scenarios):
        sys.exit("Expected 23 distinct regression scenarios in golden.sha256")

    def run(*args):
        return subprocess.run(
            [sys.executable, *map(str, args)], cwd=ROOT, env=env, capture_output=True, timeout=60, check=False
        )

    passed = 0
    for expected, case in scenarios:
        try:
            result = run(HERE / "sim_world.py", PHOTO, case)
        except subprocess.TimeoutExpired:
            print(f"FAIL {case}: timed out")
            continue
        actual = hashlib.sha256(result.stdout.rstrip(b"\n") + b"\n").hexdigest()
        if result.returncode == 0 and actual == expected:
            passed += 1
            print(f"ok   {case}")
        else:
            print(f"FAIL {case}: exit={result.returncode}, expected={expected}, actual={actual}")
            print(result.stderr.decode(errors="replace"))
    check_count = 0
    for test in CHECKS:
        try:
            result = run(HERE / test)
        except subprocess.TimeoutExpired:
            print(f"FAIL {test}: timed out")
            continue
        print(result.stdout.decode(errors="replace"), end="")
        print(result.stderr.decode(errors="replace"), end="")
        print(f"{'ok  ' if result.returncode == 0 else 'FAIL'} {test}")
        check_count += result.returncode == 0
    print(f"Regression scenarios: {passed}/{len(scenarios)}; test modules: {check_count}/{len(CHECKS)}")
    return int(passed != len(scenarios) or check_count != len(CHECKS))


if __name__ == "__main__":
    raise SystemExit(main())
