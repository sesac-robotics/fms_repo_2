"""The service reads the measured tracker and Phase 5 lock policy directly."""
import os
from math import isfinite
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parent.parent
PACKAGE = ROOT/"person_following"
RESULTS = ROOT/"results/person_following/phase6"
SOURCE = ROOT/"data/test_dataset"
TRACKING = ROOT/"experiments/reid/target_tracking"
if str(TRACKING) not in sys.path:
    sys.path.insert(0,str(TRACKING))


def read_yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def load_settings():
    cfg = read_yaml(Path(os.environ.get("FOLLOW_CONFIG", PACKAGE/"config.yaml")))
    if "base_config" in cfg:
        base = read_yaml(ROOT/cfg["base_config"])
        if set(cfg) != {"base_config", "spatial"} or base.get("reid_execution", {}).get("mode") != "hybrid":
            raise ValueError("A spatial overlay must use the final Phase 7 Hybrid configuration")
        cfg = dict(base, spatial=cfg["spatial"])
    if "spatial" in cfg:
        spatial = cfg["spatial"]
        for key in ("desired_distance_m", "distance_deadband_m", "alignment_deadband_deg", "max_data_age_s",
                    "loss_history_s"):
            if not isfinite(spatial[key]) or spatial[key] <= 0:
                raise ValueError(f"Invalid spatial setting: {key}")
        if not 0 < spatial["loss_direction_consistency"] <= 1 or spatial["loss_min_samples"] < 3:
            raise ValueError("Invalid loss direction settings")
        if live := spatial.get("live_monitor"):
            for key in ("display_confidence","selection_confidence"):
                if not 0 <= live[key] <= 1:
                    raise ValueError(f"Invalid live confidence: {key}")
            for key in ("loss_confirmation_s","recovery_cooldown_s"):
                if not isfinite(live[key]) or live[key] <= 0:
                    raise ValueError(f"Invalid live timing: {key}")
            if type(live["selection_confirmations"]) is not int or live["selection_confirmations"] < 1:
                raise ValueError("Invalid live selection confirmation count")
    selected = read_yaml(ROOT/cfg["phase5_config"])
    cfg["policy"] = selected["policies"][cfg["reid"]]
    cfg["tracker"] = read_yaml(ROOT/cfg["tracker_config"])
    expected = {"recovery_threshold":.60,"anchor_floor":.55,"confirmation_frames":2,"inference_interval":1}
    if any(cfg["policy"].get(k)!=v for k,v in expected.items()):
        raise ValueError("Phase 5 policy differs from the requested OSNet x1.0 configuration")
    return cfg
