"""CLI for standalone inspection using the building model."""
import argparse
from contextlib import closing
from itertools import chain
import json
import os
from pathlib import Path
import signal
import sys
from threading import Event

from .inspection import InspectionSession, InspectionSettings
from .inspection_sources import video_frames, webcam_frames
from .media import annotate


class Preview:
    """Optional local display. The installed OpenCV may be a headless build."""

    def __init__(self, stop):
        from PyQt5 import QtCore, QtGui, QtWidgets

        self.qt = QtCore.Qt
        self.gui = QtGui
        self.app = QtWidgets.QApplication([])
        self.window = QtWidgets.QLabel()
        self.window.setWindowTitle("Facility inspection")
        self.app.lastWindowClosed.connect(stop.set)
        self.shortcuts = [
            QtWidgets.QShortcut(QtGui.QKeySequence(key), self.window, activated=stop.set)
            for key in ("q", "Escape")
        ]
        self.window.show()

    def show(self, frame):
        height, width = frame.shape[:2]
        image = self.gui.QImage(frame.data, width, height, frame.strides[0], self.gui.QImage.Format_BGR888)
        pixmap = self.gui.QPixmap.fromImage(image)
        if width > 960 or height > 640:
            pixmap = pixmap.scaled(960, 640, self.qt.KeepAspectRatio, self.qt.SmoothTransformation)
        self.window.setPixmap(pixmap)
        self.app.processEvents()

    def close(self):
        self.window.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--source", type=Path, help="Local video file")
    inputs.add_argument("--camera", help="Local webcam index or device path")
    parser.add_argument("--output", type=Path, required=True, help="Parent directory for inspection sessions")
    parser.add_argument("--fps", type=float, default=4, help="Target inference FPS; 0 uses all available frames")
    parser.add_argument("--confidence", type=float, help="Detection threshold; building default is 0.15")
    parser.add_argument("--min-observations", type=int, default=2)
    parser.add_argument("--min-observation-seconds", type=float, default=0,
                        help="Minimum source time from first tracked observation to confirmation")
    parser.add_argument("--track-hold-seconds", type=float,
                        help="Expire unmatched tracks by source time instead of the default eight updates")
    parser.add_argument("--warmup-frames", type=int, default=0,
                        help="Repeat detector inference on the first source frame before opening a session")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--show", action="store_true", help="Display boxes and track IDs; press q or Esc to stop")
    args = parser.parse_args()
    stop = Event()
    interruption = None

    def request_stop(signum, _frame):
        nonlocal interruption
        interruption = signum
        stop.set()

    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    session = None
    preview = None
    try:
        settings = InspectionSettings(fps=args.fps, confidence=args.confidence,
                                      min_observations=args.min_observations, imgsz=args.imgsz,
                                      device=args.device, track_hold_seconds=args.track_hold_seconds,
                                      min_observation_seconds=args.min_observation_seconds,
                                      warmup_frames=args.warmup_frames)
        is_video = args.source is not None
        source = str(args.source.resolve()) if is_video else f"webcam:{args.camera}"
        timestamp_basis = "frame_index / nominal_fps" if is_video else "elapsed_seconds_at_webcam_read"
        frames = video_frames(args.source, args.fps, stop) if is_video else webcam_frames(args.camera, args.fps, stop)
        with closing(frames):
            first = next(frames, None) if args.warmup_frames else None
            if stop.is_set():
                return 128 + interruption if interruption is not None else 0
            session = InspectionSession(args.output, settings, source=source, timestamp_basis=timestamp_basis,
                                        warmup_frame=first[0] if first is not None else None)
            print(json.dumps({"results": str(session.results_path)}, ensure_ascii=False), flush=True)
            if args.show:
                if (sys.platform.startswith("linux")
                        and not any(os.environ.get(key) for key in ("DISPLAY", "WAYLAND_DISPLAY", "QT_QPA_PLATFORM"))):
                    raise RuntimeError("--show needs a display; omit it for headless inspection")
                preview = Preview(stop)
            # Replay the first file frame; live capture has newer frames waiting after warm-up.
            inspection_frames = chain((first,), frames) if first is not None and is_video else frames
            for frame, index, timestamp in inspection_frames:
                if stop.is_set():
                    break
                detections, new_records = session.process_frame(frame, index, timestamp)
                for record in new_records:
                    print(json.dumps({"confirmed": record}, ensure_ascii=False), flush=True)
                if preview is not None:
                    preview.show(annotate(frame, detections, "building", index))
        result = session.finish("interrupted" if stop.is_set() else "completed")
        print(json.dumps({"status": result["status"], **result["metrics"]}), flush=True)
        return 128 + interruption if interruption is not None else 0
    except Exception as exc:
        if session is not None:
            try:
                session.finish("failed", exc)
            except OSError as save_error:
                print(f"Cannot finalize inspection: {save_error}", file=sys.stderr)
        parser.exit(1, f"{type(exc).__name__}: {exc}\n")
    finally:
        if preview is not None:
            preview.close()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
