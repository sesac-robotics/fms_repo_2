
import argparse
import csv
import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import torch
from ultralytics import YOLO


def evaluate_video(model, video_path, relative_path, output_dir, args):

    cap = cv2.VideoCapture(str(video_path))

    if not cap.isOpened():
        raise RuntimeError(f"Cannot open: {video_path}")

    source_fps = cap.get(cv2.CAP_PROP_FPS)
    category = relative_path.parts[0]

    frame_count = 0
    detected_frames = 0

    consecutive_misses = 0
    max_consecutive_misses = 0

    confidences = []
    inference_times = []
    processing_times = []
    frame_results = []

    writer = None

    predict_options = {
        "imgsz": args.imgsz,
        "conf": args.conf,
        "classes": [0],
        "device": args.device,
        "verbose": False,
    }

    try:
        ret, frame = cap.read()

        if not ret:
            raise RuntimeError(f"Empty video: {video_path}")

        height, width = frame.shape[:2]

        # Warm-up: exclude initial model initialization
        for _ in range(5):
            model.predict(frame, **predict_options)

        if args.save_video:
            save_path = output_dir / "videos" / relative_path
            save_path.parent.mkdir(parents=True, exist_ok=True)

            if source_fps <= 0:
                raise RuntimeError("Invalid source FPS")

            writer = cv2.VideoWriter(
                str(save_path),
                cv2.VideoWriter_fourcc(*"mp4v"),
                source_fps,
                (width, height),
            )

            if not writer.isOpened():
                raise RuntimeError("VideoWriter initialization failed")

        while ret:

            start = time.perf_counter()

            result = model.predict(
                frame,
                **predict_options,
            )[0]

            boxes = result.boxes

            scores = boxes.conf.cpu().numpy()
            coordinates = boxes.xyxy.cpu().numpy()

            processing_ms = (
                time.perf_counter() - start
            ) * 1000

            inference_ms = result.speed["inference"]

            num_persons = len(scores)
            detected = num_persons > 0

            inference_times.append(inference_ms)
            processing_times.append(processing_ms)

            if detected:
                detected_frames += 1
                consecutive_misses = 0
                confidences.extend(scores.tolist())

            else:
                consecutive_misses += 1

                max_consecutive_misses = max(
                    max_consecutive_misses,
                    consecutive_misses,
                )

            detections = [
                {
                    "bbox": box.tolist(),
                    "confidence": float(score),
                }
                for box, score in zip(coordinates, scores)
            ]

            frame_results.append({
                "video": str(relative_path),
                "category": category,
                "frame_index": frame_count,
                "person_detected": int(detected),
                "num_persons": num_persons,
                "max_confidence": (
                    float(scores.max()) if detected else None
                ),
                "inference_ms": round(inference_ms, 4),
                "processing_ms": round(processing_ms, 4),
                "detections": json.dumps(detections),
            })

            if writer is not None:

                annotated_frame = result.plot()

                status = (
                    f"Persons: {num_persons} | "
                    f"{processing_ms:.1f} ms"
                )

                cv2.putText(
                    annotated_frame,
                    status,
                    (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    1,
                )

                writer.write(annotated_frame)

            frame_count += 1

            if frame_count % 100 == 0:
                print(
                    f"  Processed {frame_count} frames",
                    end="\r",
                )

            ret, frame = cap.read()

    finally:
        cap.release()

        if writer is not None:
            writer.release()

    detection_rate = (
        detected_frames / frame_count
    ) * 100

    average_processing_ms = float(
        np.mean(processing_times)
    )

    summary = {
        "video": str(relative_path),
        "category": category,
        "width": width,
        "height": height,
        "source_fps": round(source_fps, 2),
        "total_frames": frame_count,
        "detected_frames": detected_frames,
        "undetected_frames": frame_count - detected_frames,

        "detection_rate": round(detection_rate, 2),

        "false_positive_frame_rate": (
            round(detection_rate, 2)
            if category == "negative" else None
        ),

        "average_confidence": (
            round(float(np.mean(confidences)), 4)
            if confidences else None
        ),

        "max_consecutive_misses": (
            max_consecutive_misses
            if category != "negative" else None
        ),

        "average_inference_ms": round(
            float(np.mean(inference_times)), 4
        ),

        "average_processing_ms": round(
            average_processing_ms, 4
        ),

        "p95_processing_ms": round(
            float(np.percentile(processing_times, 95)), 4
        ),

        "processing_fps": round(
            1000 / average_processing_ms, 2
        ),
    }

    print(f"\n  Frames     : {frame_count}")
    print(f"  Detection  : {detection_rate:.2f}%")
    print(f"  Confidence : {summary['average_confidence']}")
    print(f"  Inference  : {summary['average_inference_ms']} ms")
    print(f"  FPS        : {summary['processing_fps']}")

    return summary, frame_results


def save_csv(path, rows):

    if not rows:
        return

    with open(path, "w", newline="", encoding="utf-8") as f:

        writer = csv.DictWriter(
            f,
            fieldnames=list(rows[0].keys()),
        )

        writer.writeheader()
        writer.writerows(rows)


def main(model_factory=YOLO):

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--data-dir",
        default="data/test_dataset",
    )

    parser.add_argument(
        "--weights",
        default="yolo26n.pt",
    )

    parser.add_argument(
        "--output",
        default="results/detection",
    )

    parser.add_argument(
        "--device",
        default="0",
    )

    parser.add_argument(
        "--imgsz",
        type=int,
        default=640,
    )

    parser.add_argument(
        "--conf",
        type=float,
        default=0.25,
    )

    parser.add_argument(
        "--save-video",
        action="store_true",
    )

    args = parser.parse_args()

    data_dir = Path(args.data_dir)

    videos = sorted(
        data_dir.rglob("*.mp4")
    )

    if not videos:
        raise RuntimeError(
            f"No videos found: {data_dir}"
        )

    model_name = Path(args.weights).stem

    run_name = (
        f"{model_name}_"
        f"imgsz{args.imgsz}_"
        f"conf{args.conf}_"
        f"{datetime.now():%Y%m%d_%H%M%S}"
    )

    output_dir = Path(args.output) / run_name
    output_dir.mkdir(parents=True, exist_ok=False)

    print("=" * 50)
    print(f"Model      : {model_name}")
    print(f"Device     : {args.device}")
    print(f"Image size : {args.imgsz}")
    print(f"Confidence : {args.conf}")
    print(f"Videos     : {len(videos)}")
    print(f"Output     : {output_dir}")
    print("=" * 50)

    model = model_factory(args.weights)

    # Verify person class ID
    if model.names[0] != "person":
        raise RuntimeError("Class 0 is not person")

    all_summaries = []
    all_frame_results = []
    failed_videos = []

    for i, video_path in enumerate(videos, start=1):

        relative_path = video_path.relative_to(data_dir)

        print(
            f"\n[{i}/{len(videos)}] {relative_path}"
        )

        try:
            summary, frame_results = evaluate_video(
                model,
                video_path,
                relative_path,
                output_dir,
                args,
            )

            all_summaries.append(summary)
            all_frame_results.extend(frame_results)

        except RuntimeError as e:
            print(f"Error: {e}")
            failed_videos.append({
                "video": str(relative_path),
                "error": str(e),
            })

        # Save intermediate results
        save_csv(
            output_dir / "video_summary.csv",
            all_summaries,
        )

        save_csv(
            output_dir / "frame_results.csv",
            all_frame_results,
        )

    config = vars(args).copy()
    config.update({
        "model": model_name,
        "torch_version": torch.__version__,
        "opencv_version": cv2.__version__,
        "cuda_available": torch.cuda.is_available(),
        "total_videos": len(videos),
        "completed_videos": len(all_summaries),
        "failed_videos": failed_videos,
    })

    with open(
        output_dir / "config.json",
        "w",
        encoding="utf-8",
    ) as f:
        json.dump(
            config,
            f,
            indent=4,
            ensure_ascii=False,
        )

    print("\n" + "=" * 50)
    print("Evaluation completed")
    print(f"Completed: {len(all_summaries)}/{len(videos)}")
    print(f"Results  : {output_dir}")
    print("=" * 50)


if __name__ == "__main__":
    main()
