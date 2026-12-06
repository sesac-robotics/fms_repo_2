"""Create aggregate figures and validate the Phase 8 telemetry stream."""
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path

from jsonschema import Draft202012Validator
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT/"results/person_following/control_interface"


def main():
    schema = json.loads((ROOT/"person_following/target_information.schema.json").read_text())
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema)
    with (OUT/"frames.jsonl").open() as data:
        for count, line in enumerate(data,1):
            validator.validate(json.loads(line))
    assert count == 3586
    with (OUT/"summary.csv").open(newline="") as handle:
        summary = list(csv.DictReader(handle))
    markers = json.loads((OUT/"loss_review.json").read_text())
    by_phase = defaultdict(Counter)
    old_count = 0
    for markers_in_clip in markers.values():
        for mark in markers_in_clip:
            by_phase[mark["phase"]][mark["direction"]] += 1
            old_count += mark["phase"] == "Phase 6"
    assert old_count == 14
    labels = [row["scenario"].replace("_"," ") for row in summary]
    fig, axes = plt.subplots(1,2,figsize=(11.3,4.2),layout="constrained",width_ratios=[1.45,1])
    ax = axes[0]
    ys = np.arange(len(labels))
    ax.barh(ys,[int(row["visible"]) for row in summary],height=.62,color="#dfe9ee",label="Target visible")
    ax.barh(ys,[int(row["bbox_distance_valid"]) for row in summary],height=.62,color="#126f66",label="Valid BBox distance")
    ax.set(yticks=ys,yticklabels=labels,xlabel="Frames",title="Distance coverage on existing videos")
    ax.invert_yaxis()
    ax.legend(loc="lower right",frameon=False)
    ax = axes[1]
    phases = ("Phase 6","Phase 8 Hybrid")
    offset = np.zeros(len(phases))
    for name,color in (("LEFT","#37588f"),("RIGHT","#a4672e"),("UNKNOWN","#838e9a")):
        count_by_phase = [by_phase[phase][name] for phase in phases]
        containers = ax.bar(phases,count_by_phase,bottom=offset,color=color,label=name,width=.55)
        ax.bar_label(containers,labels=[str(c) if c else "" for c in count_by_phase],label_type="center",color="white")
        offset += count_by_phase
    ax.set(ylabel="Loss transitions",title="Camera-relative loss estimates",ylim=(0,max(offset)+3))
    ax.legend(loc="upper center",ncols=3,fontsize=8,frameon=False)
    for ax in axes:
        ax.spines[["top","right"]].set_visible(False)
    fig.savefig(OUT/"spatial_validation.png",dpi=160)
    print("Validated",count,"JSON frames with Phase 8 schema",flush=True)


if __name__ == "__main__":
    main()
