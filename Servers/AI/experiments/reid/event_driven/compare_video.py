"""Render matched evaluation frames from the recorded policies without rerunning models."""
import argparse
import ast
import csv
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from person_following.settings import SOURCE
from person_following.video import Video
from io_data import DATA, approved_videos

import cv2
import numpy as np

OUTPUT = ROOT / "results/reid/event_driven"


def draw(image, title, row):
    canvas = image.copy()
    box = ast.literal_eval(row["target_bbox"]) if row["target_bbox"] else None
    if box:
        x1, y1, x2, y2 = map(int, box)
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (55, 220, 255), 3)
    triggers = ast.literal_eval(row["trigger_reasons"])
    similarity = row["target_similarity"]
    cached = row["cached_similarity"]
    sim = f"Fresh {float(similarity):.3f}" if similarity else f"Cached {float(cached):.3f}" if cached else "No score"
    elapsed = row["time_since_last_reid"]
    since = f"{float(elapsed):.2f}s" if elapsed else "-"
    reduction = row["reid_frame_reduction"]
    reduction = f"{100*float(reduction):.0f}%" if reduction else "-"
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 84), (23, 42, 35), -1)
    lines = (f"{title}   F{row['frame_index']}   {row['target_state']}",
             f"Re-ID {'ON' if row['reid_executed']=='True' else 'OFF'}   {sim}   Last {since}",
             f"Calls {row['reid_calls_total']}   Crops {row['reid_crops_total']}   Skipped {reduction}",
             ", ".join(triggers) or "-")
    for index, line in enumerate(lines):
        cv2.putText(canvas, line, (8, 18+index*20), cv2.FONT_HERSHEY_SIMPLEX, .46, (255, 255, 255), 1, cv2.LINE_AA)
    return canvas


def render(video_path, out, a, b, candidate, ffmpeg):
    video = Video(video_path)
    fps = video.fps
    process = None
    temp = out.with_suffix(".part.mp4")
    try:
        for reference, selected in zip(a, b, strict=True):
            frame = video.read()
            if frame is None or frame.index != int(reference["frame_index"]) or frame.index != int(selected["frame_index"]):
                raise ValueError("Comparison frames do not align")
            combined = np.concatenate((draw(frame.image, "Every-frame", reference),
                                       draw(frame.image, candidate, selected)), axis=1)
            if process is None:
                size = f"{combined.shape[1]}x{combined.shape[0]}"
                process = subprocess.Popen([ffmpeg, "-v", "error", "-y", "-f", "rawvideo", "-pixel_format", "bgr24",
                                            "-video_size", size, "-framerate", str(fps), "-i", "-", "-an",
                                            "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(temp)],
                                           stdin=subprocess.PIPE)
            process.stdin.write(combined.tobytes())
        if video.read() is not None or process is None:
            raise ValueError("Comparison does not cover the entire clip")
    except BaseException:
        if process:
            process.terminate()
        raise
    finally:
        video.close()
        if process:
            process.stdin.close()
            status = process.wait()
    if status:
        raise RuntimeError("FFmpeg video rendering failed")
    temp.replace(out)
    return fps


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--ffmpeg", default="ffmpeg")
    args = parser.parse_args()
    root = args.output
    manifest = json.loads((root/"experiment_manifest.json").read_text())
    candidate = json.loads((root/"selection.json").read_text())["candidate"]["policy"]
    sources = manifest["inputs"]["videos"]
    modes = ("every_frame", candidate)
    traces = []
    for mode in modes:
        with (root/"benchmark"/f"{mode}_1/frames.csv").open(newline="") as handle:
            traces.append(list(csv.DictReader(handle)))
    allowed = approved_videos(DATA/"consented_videos.csv")
    folder = root/"videos"
    folder.mkdir(exist_ok=True)
    index = {}
    for case in ("crossing", "reappearance"):
        source, = [name for name in sources if name.startswith("dynamic/"+case+"/")]
        if source not in allowed:
            raise ValueError(f"Source permission changed: {case}")
        a, b = ([row for row in trace if row["scenario"] == case] for trace in traces)
        fps = render(SOURCE/source, folder/(case+".mp4"), a, b, candidate, args.ffmpeg)
        index[case] = dict(source=source, policy=candidate, fps=fps)
    (folder/"index.json").write_text(json.dumps(index, indent=2)+"\n")


if __name__ == "__main__":
    main()
