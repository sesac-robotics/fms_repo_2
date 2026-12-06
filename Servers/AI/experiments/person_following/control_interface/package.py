"""Package reviewed code, schemas and verified Phase 8 telemetry."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parents[3]
RESULTS = ROOT/"results/person_following/control_interface"
SERVICE = ("api.py", "control.py", "control.yaml", "detector.py", "geometry.py", "lidar.py", "monitor.html",
           "monitor.js", "pipeline.py", "reid_policy.py", "ros_source.py", "ros_streams.example.yaml", "session.py",
           "settings.py", "target_information.schema.json", "video.py")
OUTPUTS = ("frames.jsonl", "summary.csv", "loss_events.json", "loss_review.json", "manifest.json",
           "spatial_validation.png", "phase6_static_distance_summary.csv", "phase6_distance_profile.json",
           "verification.md", "confluence_links.md")


def main():
    report = json_manifest()
    assert report["phase7_frame_parity"] and report["baseline_loss_events"] == 14
    files = [ROOT/"person_following"/name for name in SERVICE]
    files += [file for file in Path(__file__).parent.iterdir() if file.suffix in {".py", ".md"}]
    files += [RESULTS/name for name in OUTPUTS]
    files += [ROOT/"results/reid/event_driven/final_config.yaml",
              ROOT/"results/reid/recovery_optimization/selected_config.yaml",
              ROOT/"results/tracking/tuning/final_optimization/final_configs/deepocsort.yaml"]
    final = ROOT/"tmp/person_following_control_interface.zip"
    final.parent.mkdir(exist_ok=True)
    temporary = final.with_suffix(".part.zip")
    with ZipFile(temporary,"w",compression=ZIP_DEFLATED) as archive:
        for file in sorted(files):
            archive.write(file,file.relative_to(ROOT))
    with ZipFile(temporary) as archive:
        assert archive.testzip() is None
    temporary.replace(final)
    print(final)


def json_manifest():
    import json
    return json.loads((RESULTS/"manifest.json").read_text())


if __name__ == "__main__":
    main()
