"""Shared file inference service for the CLI and local web UI."""
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import time
import cv2
from .backends import create_detector
from .contracts import SCHEMA_VERSION
from .pipeline import DefectPipeline
from .media import annotate, sha256

ROOT = Path(__file__).resolve().parents[1]
IMAGE_SUFFIXES = {".png", ".jpg", ".jpeg", ".bmp", ".webp"}


def models():
    return json.loads((ROOT / "configs/models.json").read_text())


def save_json(path, value):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    temp.replace(path)


def process_media(model, source, output, confidence=None, device="cpu", imgsz=640, show=False, tracker="botsort"):
    source, output = Path(source).resolve(), Path(output).resolve()
    cfg = models()[model]
    conf = cfg["confidence"] if confidence is None else confidence
    if not 0 <= conf <= 1 or imgsz <= 0:
        raise ValueError("Invalid confidence or image size")
    if not source.is_file() or source.suffix.lower() not in IMAGE_SUFFIXES | {".mp4"}:
        raise ValueError("Input must be an image or MP4 file")
    output.mkdir(parents=True, exist_ok=False)
    original = output / ("original" + source.suffix.lower())
    shutil.copy2(source, original)
    video = source.suffix.lower() == ".mp4"
    result_path = output / ("annotated.mp4" if video else "annotated.png")
    meta = dict(schema_version=SCHEMA_VERSION, status="running", model=model, model_config=cfg,
                source=str(source), source_sha256=sha256(original), original=original.name,
                output=result_path.name, confidence_threshold=conf, device=device, imgsz=imgsz,
                frames_processed=0, detections_total=0,
                timestamp_basis="frame_index / nominal_fps" if video else "still_image",
                started_at=datetime.now(timezone.utc).isoformat())
    save_json(output / "run.json", meta)
    capture = writer = None
    count = total = 0
    try:
        detector = create_detector(cfg, ROOT, conf, device, imgsz)
        pipeline = DefectPipeline(detector, tracker if video else "none")
        meta["pipeline"] = pipeline.metadata()
        meta["model_classes"] = detector.names
        fps, expected = None, 1
        if video:
            capture = cv2.VideoCapture(str(original))
            if not capture.isOpened():
                raise ValueError("Cannot open MP4")
            fps = float(capture.get(cv2.CAP_PROP_FPS))
            expected = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
            if not math.isfinite(fps) or fps <= 0:
                raise ValueError("Invalid video FPS")
            meta.update(fps=fps, expected_frames=expected, audio_preserved_in_result=False, codec="mp4v")
        else:
            meta["expected_frames"] = 1
        save_json(output / "run.json", meta)
        with (output / "results.jsonl").open("w", encoding="utf-8") as results:
            while True:
                if video:
                    ok, frame = capture.read()
                    if not ok:
                        break
                else:
                    if count:
                        break
                    frame = cv2.imread(str(original))
                    if frame is None:
                        raise ValueError("Cannot decode image")
                h, w = frame.shape[:2]
                if video and (h % 2 or w % 2):
                    raise ValueError("MP4 dimensions must be even")
                start = time.perf_counter()
                detections = pipeline.process(frame, count)
                pipeline_ms = (time.perf_counter() - start) * 1000
                inference_ms = pipeline.inference_ms
                overlay = annotate(frame, detections, model, count)
                if video:
                    if writer is None:
                        writer = cv2.VideoWriter(str(result_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
                        if not writer.isOpened():
                            raise RuntimeError("Cannot create result MP4")
                    writer.write(overlay)
                elif not cv2.imwrite(str(result_path), overlay):
                    raise RuntimeError("Cannot write result image")
                record = dict(schema_version=SCHEMA_VERSION, model=model, model_repo=cfg["repo_id"],
                              model_revision=cfg["revision"], source=original.name, frame_index=count,
                              timestamp_s=count / fps if fps else 0.0, width=w, height=h,
                              bbox_format="xyxy", coordinate_space="original_pixels",
                              pipeline=pipeline.metadata(), tracking_ms=round(pipeline.tracking_ms, 3),
                              pipeline_ms=round(pipeline_ms, 3),
                              inference_ms=round(inference_ms, 3), detections=[asdict(d) for d in detections])
                results.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
                results.flush()
                count += 1
                total += len(detections)
                meta.update(frames_processed=count, detections_total=total)
                if count % 5 == 0:
                    save_json(output / "run.json", meta)
                if show:
                    cv2.imshow("Facility defects - q to stop", overlay)
                    if cv2.waitKey(max(1, round(1000 / fps)) if fps else 0) & 0xFF == ord("q"):
                        meta["status"] = "stopped_by_user"
                        break
        if count == 0:
            raise ValueError("No decodable frames")
        if meta["status"] != "stopped_by_user":
            if video and expected > 0 and count != expected:
                raise RuntimeError(f"Partial video: {count}/{expected} frames")
            meta["status"] = "complete"
    except BaseException as exc:
        meta.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        raise
    finally:
        if capture is not None:
            capture.release()
        if writer is not None:
            writer.release()
        if show:
            cv2.destroyAllWindows()
        meta.update(frames_processed=count, detections_total=total,
                    finished_at=datetime.now(timezone.utc).isoformat())
        save_json(output / "run.json", meta)
    return meta
