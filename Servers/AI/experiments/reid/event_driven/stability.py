"""Quarantine entire rounds when the shared detector shows substantial environment drift."""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MODES = ("tracking_only", "every_frame", "periodic_2", "periodic_5", "event_driven", "hybrid")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=ROOT/"results/reid/event_driven")
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--quarantine", action="store_true")
    args = parser.parse_args()
    diagnostics = args.output/"diagnostics"
    diagnostics.mkdir(exist_ok=True)
    threshold = 1.35
    rounds = []
    for repeat in range(1, args.repeat+1):
        folders = {mode: args.output/"benchmark"/f"{mode}_{repeat}" for mode in MODES}
        measurements = {}
        for mode, folder in folders.items():
            if not (folder/"complete.json").is_file():
                raise ValueError(f"Missing complete benchmark result for {mode} in round {repeat}")
            with (folder/"summary.csv").open(newline="") as handle:
                row = next(csv.DictReader(handle))
            measurements[mode] = float(row["detection_mean_ms"])
        ratio = max(measurements.values())/min(measurements.values())
        summary = dict(repeat=repeat, detector_mean_ms=measurements, max_to_min=ratio, accepted=ratio <= threshold)
        rounds.append(summary)
        if not summary["accepted"] and args.quarantine:
            created = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            record = diagnostics/f"round_{repeat}_{created}"
            record.mkdir()
            (record/"stability.json").write_text(json.dumps(summary, indent=2)+"\n")
            for folder in folders.values():
                folder.rename(record/folder.name)
        print("Detector stability", repeat, f"max/min {ratio:.3f}", "accepted" if summary["accepted"] else "remeasure",
              flush=True)
    (diagnostics/"stability.json").write_text(json.dumps(dict(detector_max_to_min_limit=threshold, rounds=rounds),
                                                        indent=2)+"\n")
    return 0 if all(row["accepted"] for row in rounds) else 2


if __name__ == "__main__":
    raise SystemExit(main())
