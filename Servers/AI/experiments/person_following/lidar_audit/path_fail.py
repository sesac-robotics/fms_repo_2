"""Emulated scans that fail the path rule (unchanged evaluation) per scan mode, and why. Read-only.
python -B path_fail.py CYCLE_DIR
"""
from pathlib import Path
import sys, collections
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_control"))
import raw_compare as rc
from coverage_shadow import evaluate
from person_following.sensor_fusion.scan import Scan
cyc = sys.argv[1]
ros = rc.load_ros(cyc + "/ros"); rc.LIM.update(ros["lim"])
for mode in ("DenseBoost", "Standard"):
    revs = rc.settled(rc.read_bin(f"{cyc}/sdk-{mode}.bin"))[0]
    fails = collections.Counter(); ex = []
    for i, (_, _, nd) in enumerate(revs):
        r = rc.emulate(nd)[0]
        sc = Scan(1, "rplidar_link", ros["angle_min"], ros["inc"], rc.LIM["range_min"], rc.LIM["range_max"], 0.1, 0., tuple(r), 1, 0., base_from_scan=ros["base"])
        e = evaluate(sc, [0.10])
        if not e["new_body"]:
            fails[(e["unobserved_m"] > 0.10, e["body_unobserved_m"] > 0.03)] += 1
            if len(ex) < 4: ex.append((i, e["unobserved_m"], e["body_unobserved_m"], e["at_x_m"]))
    print(mode, len(revs), dict(fails), ex)
