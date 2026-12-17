"""Media I/O and rendering do not depend on model runtimes."""
import hashlib
from pathlib import Path
import cv2


def sha256(path):
    with Path(path).open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def annotate(frame, detections, model, index):
    out = frame.copy()
    h, w = out.shape[:2]
    font = max(0.5, min(h, w) / 1000)
    cv2.rectangle(out, (0, 0), (w, 30), (25, 32, 40), -1)
    cv2.putText(out, f"{model} | frame {index} | detections {len(detections)}",
                (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    for d in detections:
        x1, y1, x2, y2 = map(lambda v: int(round(v)), d.bbox_xyxy)
        x1, x2 = max(0, x1), min(w - 1, x2)
        y1, y2 = max(0, y1), min(h - 1, y2)
        color = (62, 224, 255)
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
        label = f"{d.defect_type} {d.confidence:.3f}"
        if d.track_id is not None:
            label += f" ID={d.track_id}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, font, 1)
        tx, ty = min(x1, max(0, w - tw - 6)), max(th + 6, y1)
        cv2.rectangle(out, (tx, ty - th - 6), (min(w - 1, tx + tw + 5), ty + 2), color, -1)
        cv2.putText(out, label, (tx + 2, ty - 2), cv2.FONT_HERSHEY_SIMPLEX,
                    font, (0, 0, 0), 1, cv2.LINE_AA)
    return out
