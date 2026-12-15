"""Fetch pinned official sources and Re-ID checkpoints into the local model folder."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import subprocess
import sys
from urllib.request import urlopen

from common import HERE, RESULTS, atomic_write, sha256, write_json
from models.adapters import HOME, MODELS, SOURCES, checkpoint_path


def upstream(family, source, revision):
    repository = HOME / "upstream" / family
    repository.parent.mkdir(parents=True, exist_ok=True)
    if not repository.exists():
        repository.mkdir()
        subprocess.run(["git", "init", "-q", str(repository)], check=True)
    head = subprocess.run(["git", "-C", str(repository), "rev-parse", "HEAD"], capture_output=True, text=True)
    if head.returncode == 0:
        if head.stdout.strip() != revision:
            raise ValueError(f"Existing {family} checkout is at a different revision")
        return repository
    subprocess.run(["git", "-C", str(repository), "fetch", "--depth=1", source, revision], check=True)
    subprocess.run(["git", "-C", str(repository), "checkout", "--detach", "FETCH_HEAD"], check=True)
    return repository


def download(name, spec):
    path = checkpoint_path(name)
    if not path.exists():
        def fetch(output):
            with urlopen(spec.get("download_url", spec["checkpoint_url"]), timeout=120) as response:
                if "text/html" in response.headers.get("Content-Type", ""):
                    raise ValueError("Checkpoint server returned HTML")
                shutil.copyfileobj(response, output)
        atomic_write(path, fetch, binary=True)
    return {"file": path.name, "bytes": path.stat().st_size, "sha256": sha256(path)}


def capture(job, *args):
    try:
        return {"status": "available", "result": str(job(*args))} if job is upstream else {
            "status": "available", **job(*args)}
    except Exception as error:
        return {"status": "failed", "error": f"{type(error).__name__}: {error}"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install-isolated-deps", action="store_true")
    args = parser.parse_args()
    report = {}
    if args.install_isolated_deps:
        report["dependencies"] = subprocess.run([sys.executable, "-m", "pip", "install",
            "--target", str(HOME / "deps"), "--no-deps", "-r", str(HERE / "adapter_dependencies.txt")]).returncode
    with ThreadPoolExecutor(max_workers=6) as pool:
        source_jobs = {name: pool.submit(capture, upstream, name, *source) for name, source in SOURCES.items()}
        weight_jobs = {name: pool.submit(capture, download, name, spec) for name, spec in MODELS.items()}
        report["sources"] = {name: job.result() for name, job in source_jobs.items()}
        report["checkpoints"] = {name: job.result() for name, job in weight_jobs.items()}
    write_json(RESULTS / "model_preparation.json", report)


if __name__ == "__main__":
    main()
