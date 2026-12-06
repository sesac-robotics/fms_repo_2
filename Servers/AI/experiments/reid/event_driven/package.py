"""Package measured Phase 7 evidence without embedding, crop or video payloads."""
import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


ROOT = Path(__file__).resolve().parents[3]
RESULTS = ROOT / "results/reid/event_driven"
DEFAULT_ZIP = ROOT / "tmp/reid_event_driven_optimization.zip"
DELTA = ("pipeline.py", "reid_policy.py", "config.yaml", "monitor.html", "monitor.js", "settings.py", "api.py")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=RESULTS)
    parser.add_argument("--archive", type=Path, default=DEFAULT_ZIP)
    args = parser.parse_args()
    result = args.output
    mandatory = ("comparison.csv", "per_repeat.csv", "trigger_counts.csv", "sweep.csv", "policies.json",
                 "motion_cost_distribution.json", "experiment_manifest.json", "selection.json", "final_config.yaml",
                 "confluence_links.md", "phase6_parity.csv")
    files = [(ROOT/"person_following"/f, Path("person_following")/f) for f in DELTA]
    files.extend((p, p.relative_to(ROOT)) for p in Path(__file__).parent.iterdir() if p.suffix in {".py", ".md"})
    for name in ("results/reid/recovery_optimization/selected_config.yaml",
                 "results/tracking/tuning/final_optimization/final_configs/deepocsort.yaml"):
        files.append((ROOT/name, Path(name)))
    evidence = [result/name for name in mandatory]
    evidence.extend(result.glob("figures/*.png"))
    evidence.extend(result.glob("benchmark/*/*.csv"))
    evidence.extend(result.glob("benchmark/*/*.json"))
    evidence.extend(result.glob("smoke/*/*.csv"))
    evidence.extend(result.glob("smoke/*/*.json"))
    evidence.extend(result.glob("phase6_reproduction/*.csv"))
    evidence.extend(result.glob("phase6_reproduction/clips/*/frames.csv"))
    evidence.extend(result.glob("replay/initial_*/*.csv"))
    evidence.extend(result.glob("replay/initial_*/*.json"))
    evidence.extend(result.glob("videos/index.json"))
    evidence.extend(result.glob("diagnostics/stability.json"))
    evidence.extend(result.glob("diagnostics/phase6_service_original.tar.gz"))
    evidence.extend(result.glob("diagnostics/round_*/stability.json"))
    evidence.extend(result.glob("diagnostics/round_*/*/summary.csv"))
    files.extend((path, Path("results/reid/event_driven")/path.relative_to(result)) for path in evidence)
    args.archive.parent.mkdir(parents=True, exist_ok=True)
    temp = args.archive.with_suffix(".part.zip")
    with ZipFile(temp, mode="w", compression=ZIP_DEFLATED, compresslevel=6) as archive:
        for source, relative in files:
            archive.write(source, relative)
    with ZipFile(temp) as archive:
        failure = archive.testzip()
        if failure:
            raise ValueError(f"Archive CRC verification failed for {failure}")
    temp.replace(args.archive)
    print(args.archive, flush=True)


if __name__ == "__main__":
    main()
