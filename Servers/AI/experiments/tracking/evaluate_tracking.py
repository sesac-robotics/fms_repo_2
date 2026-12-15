import argparse
import csv
import json
import time

from collections import defaultdict
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import yaml
import ultralytics

from ultralytics.engine.results import Boxes
from ultralytics.trackers.byte_tracker import BYTETracker
from ultralytics.trackers.bot_sort import BOTSORT
from ultralytics.trackers.track_tracker import TRACKTRACK
from ultralytics.trackers.oc_sort import OCSORT
from ultralytics.trackers.deep_oc_sort import DeepOCSORT
from ultralytics.trackers.fast_tracker import FASTTracker


ROOT = Path(__file__).resolve().parents[2]


def parse_args():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--detections",
        required=True,
    )

    parser.add_argument(
        "--data-dir",
        default="data/test_dataset",
    )

    parser.add_argument(
        "--config",
        default="experiments/tracking/configs/bytetrack.yaml",
    )

    parser.add_argument(
        "--scenario",
        default="all",
    )

    parser.add_argument(
        "--save-video",
        action="store_true",
    )

    return parser.parse_args()


def resolve_path(path):

    path = Path(path)

    if path.is_absolute():
        return path

    return ROOT / path


def create_tracker(tracker_config):
    tracker_type = tracker_config["tracker_type"]
    args = SimpleNamespace(**tracker_config)

    trackers = {
        "bytetrack": BYTETracker,
        "botsort": BOTSORT,
        "tracktrack": TRACKTRACK,
        "ocsort": OCSORT,
        "deepocsort": DeepOCSORT,
        "fasttrack": FASTTracker,
    }

    if tracker_type not in trackers:
        raise ValueError(
            f"Unsupported tracker: {tracker_type}"
        )

    return trackers[tracker_type](args=args)


def load_detections(csv_path):

    videos = defaultdict(list)

    with csv_path.open() as f:

        reader = csv.DictReader(f)

        for row in reader:

            if row["category"] not in (
                "dynamic",
                "negative",
            ):
                continue

            videos[row["video"]].append({
                "frame_index": int(row["frame_index"]),
                "detections": json.loads(row["detections"]),
            })

    for video, rows in videos.items():

        rows.sort(key=lambda x: x["frame_index"])

        actual = [r["frame_index"] for r in rows]

        if actual != list(range(len(rows))):

            raise RuntimeError(
                f"Invalid frame sequence: {video}"
            )

    return videos


def convert_boxes(detections, frame_shape):

    data = []

    for det in detections:

        x1, y1, x2, y2 = det["bbox"]
        confidence = det["confidence"]

        data.append([
            x1,
            y1,
            x2,
            y2,
            confidence,
            0,
        ])

    data = np.asarray(
        data,
        dtype=np.float32,
    ).reshape(-1, 6)

    return Boxes(
        data,
        orig_shape=frame_shape[:2],
    )


def get_color(track_id):

    rng = np.random.default_rng(track_id)

    return tuple(
        int(v)
        for v in rng.integers(70, 255, size=3)
    )


def draw_tracks(frame, tracks):

    for track in tracks:

        x1, y1, x2, y2 = [
            int(v) for v in track["bbox"]
        ]

        track_id = track["track_id"]
        confidence = track["confidence"]

        color = get_color(track_id)

        cv2.rectangle(
            frame,
            (x1, y1),
            (x2, y2),
            color,
            2,
        )

        label = (
            f"ID {track_id} | "
            f"{confidence:.2f}"
        )

        cv2.putText(
            frame,
            label,
            (x1, max(20, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
        )

    return frame


def write_csv(path, rows):

    if not rows:
        return

    with path.open("w", newline="") as f:

        writer = csv.DictWriter(
            f,
            fieldnames=list(rows[0].keys()),
        )

        writer.writeheader()
        writer.writerows(rows)


def evaluate_video(
    video_name,
    rows,
    data_dir,
    output_dir,
    tracker_config,
    save_video=False,
):

    video_path = data_dir / video_name

    capture = cv2.VideoCapture(str(video_path))

    if not capture.isOpened():
        raise RuntimeError(
            f"Cannot open: {video_path}"
        )

    # 영상마다 독립적인 Tracker 생성
    tracker = create_tracker(tracker_config)

    source_fps = capture.get(
        cv2.CAP_PROP_FPS
    )

    width = int(capture.get(
        cv2.CAP_PROP_FRAME_WIDTH
    ))

    height = int(capture.get(
        cv2.CAP_PROP_FRAME_HEIGHT
    ))

    writer = None

    frame_results = []

    unique_ids = set()

    tracking_times = []

    detected_frames = 0
    tracked_frames = 0

    print("\nVideo:", video_name)
    print("Frames:", len(rows))
    print("Source FPS:", source_fps)

    try:

        if save_video:

            save_path = (
                output_dir
                / "videos"
                / video_name
            )

            save_path.parent.mkdir(
                parents=True,
                exist_ok=True,
            )

            writer = cv2.VideoWriter(
                str(save_path),
                cv2.VideoWriter_fourcc(*"mp4v"),
                source_fps,
                (width, height),
            )

            if not writer.isOpened():
                raise RuntimeError(
                    f"Cannot create: {save_path}"
                )

        for row in rows:

            ret, frame = capture.read()

            if not ret:

                raise RuntimeError(
                    "Frame synchronization failed: "
                    f"{video_name}, "
                    f"frame={row['frame_index']}"
                )

            detections = row["detections"]

            boxes = convert_boxes(
                detections,
                frame.shape,
            )

            # Tracker 단독 실행 시간
            start = time.perf_counter()

            outputs = tracker.update(
                boxes,
                img=frame,
            )

            tracking_ms = (
                time.perf_counter() - start
            ) * 1000

            outputs = np.asarray(
                outputs,
                dtype=np.float32,
            )

            if outputs.size == 0:

                outputs = outputs.reshape(0, 8)

            elif (
                outputs.ndim != 2
                or outputs.shape[1] != 8
            ):

                raise RuntimeError(
                    f"Unexpected tracker output: "
                    f"{outputs.shape}"
                )

            tracks = []

            for output in outputs:

                (
                    x1, y1, x2, y2,
                    track_id,
                    confidence,
                    class_id,
                    detection_index,
                ) = output

                track_id = int(track_id)

                tracks.append({
                    "track_id": track_id,
                    "bbox": [
                        float(x1),
                        float(y1),
                        float(x2),
                        float(y2),
                    ],
                    "confidence": float(confidence),
                    "class_id": int(class_id),
                    "detection_index": int(detection_index),
                })

                unique_ids.add(track_id)

            if detections:
                detected_frames += 1

            if tracks:
                tracked_frames += 1

            tracking_times.append(tracking_ms)

            frame_results.append({
                "video": video_name,
                "frame_index": row["frame_index"],
                "num_detections": len(detections),
                "num_tracks": len(tracks),
                "tracking_ms": tracking_ms,
                "tracks": json.dumps(tracks),
            })

            if writer is not None:

                vis = draw_tracks(
                    frame.copy(),
                    tracks,
                )

                cv2.putText(
                    vis,
                    (
                        f"Frame: {row['frame_index']} "
                        f"| Tracks: {len(tracks)} "
                        f"| {tracking_ms:.2f} ms"
                    ),
                    (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 255, 255),
                    2,
                )

                writer.write(vis)

        # CSV보다 원본 영상이 긴 경우 확인
        ret, _ = capture.read()

        if ret:

            raise RuntimeError(
                f"Video has additional frames: "
                f"{video_name}"
            )

    finally:

        capture.release()

        if writer is not None:
            writer.release()

    total_frames = len(frame_results)

    times = np.asarray(tracking_times)

    summary = {
        "video": video_name,
        "total_frames": total_frames,
        "detected_frames": detected_frames,
        "tracked_frames": tracked_frames,
        "detection_rate_percent": (
            detected_frames / total_frames * 100
        ),
        "tracking_coverage_percent": (
            tracked_frames / total_frames * 100
        ),
        "unique_track_count": len(unique_ids),
        "avg_tracking_ms": float(times.mean()),
        "p95_tracking_ms": float(
            np.percentile(times, 95)
        ),
        "p99_tracking_ms": float(
            np.percentile(times, 99)
        ),
    }

    print(
        json.dumps(
            summary,
            indent=2,
            ensure_ascii=False,
        )
    )

    return frame_results, summary


def main():

    args = parse_args()

    csv_path = resolve_path(args.detections)
    data_dir = resolve_path(args.data_dir)
    config_path = resolve_path(args.config)

    with config_path.open() as f:

        tracker_config = yaml.safe_load(f)

    tracker_type = tracker_config["tracker_type"]

    if tracker_type not in (
        "bytetrack", 
        "botsort", 
        "tracktrack",
        "ocsort",
        "deepocsort",
        "fasttrack",
    ):
        raise ValueError(
            f"Unsupported tracker: {tracker_type}"
        )

    videos = load_detections(csv_path)

    if args.scenario != "all":

        videos = {
            name: rows
            for name, rows in videos.items()
            if args.scenario in Path(name).parts
        }

    if not videos:

        raise RuntimeError(
            "No matching videos found."
        )

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output_dir = (
        ROOT
        / "results/tracking"
        / f"{tracker_type}_pico480_{timestamp}"
    )

    output_dir.mkdir(
        parents=True,
        exist_ok=False,
    )

    config = {
        "tracker": tracker_type,
        "ultralytics_version": ultralytics.__version__,
        "detection_csv": str(csv_path),
        "tracker_config": tracker_config,
        "scenario": args.scenario,
        "total_videos": len(videos),
    }

    with (output_dir / "config.json").open("w") as f:

        json.dump(config, f, indent=2)

    all_frames = []
    summaries = []

    print("=" * 60)
    print(f"{tracker_type.upper()} Evaluation")
    print("=" * 60)
    print("Videos:", len(videos))
    print("Detection CSV:", csv_path)
    print("Output:", output_dir)

    for video_name, rows in sorted(videos.items()):

        frames, summary = evaluate_video(
            video_name=video_name,
            rows=rows,
            data_dir=data_dir,
            output_dir=output_dir,
            tracker_config=tracker_config,
            save_video=args.save_video,
        )

        all_frames.extend(frames)
        summaries.append(summary)

    write_csv(
        output_dir / "frame_results.csv",
        all_frames,
    )

    write_csv(
        output_dir / "video_summary.csv",
        summaries,
    )

    print("\n" + "=" * 60)
    print("Tracking Evaluation Completed")
    print("=" * 60)

    print("Total Videos:", len(summaries))
    print("Total Frames:", len(all_frames))
    print("Results:", output_dir)


if __name__ == "__main__":

    main()