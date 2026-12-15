import cv2
import torch
import numpy as np
import argparse
from ultralytics import YOLOE

parser = argparse.ArgumentParser()
parser.add_argument("--imgsz", type=int, default=640)
parser.add_argument("--model", default="yoloe-26s-seg.pt")
parser.add_argument("--conf", type=float, default=0.15)
args = parser.parse_args()

device = 0 if torch.cuda.is_available() else "cpu"

model = YOLOE(args.model)

# Load reference image
ref = cv2.imread("boar.png", cv2.IMREAD_UNCHANGED)

if ref is None:
    raise RuntimeError("boar.png not found")

# Transparent background to white
if ref.shape[2] == 4:
    alpha = ref[:, :, 3:4].astype(np.float32) / 255
    ref = (
        ref[:, :, :3] * alpha
        + 255 * (1 - alpha)
    ).astype(np.uint8)

scale = min(1.0, 800 / ref.shape[1])
ref = cv2.resize(ref, None, fx=scale, fy=scale)

# Select reference object
x, y, w, h = cv2.selectROI("Select Wild Boar", ref)
cv2.destroyAllWindows()

if w == 0 or h == 0:
    raise RuntimeError("ROI not selected")

prompts = {
    "bboxes": np.array([[x, y, x+w, y+h]]),
    "cls": np.array([0])
}

cv2.imwrite("boar_reference.jpg", ref)

# Generate visual prompt
model.predict(
    source="boar_reference.jpg",
    refer_image="boar_reference.jpg",
    visual_prompts=prompts,
    device=device,
    verbose=False
)

print("Visual Prompt Ready")

# Camera
cap = cv2.VideoCapture("/dev/video2", cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)

if not cap.isOpened():
    raise RuntimeError("Camera open failed")

try:
    while True:
        ret, frame = cap.read()

        if not ret:
            break

        frame = cv2.rotate(frame, cv2.ROTATE_180)

        result = model.predict(
            frame,
            conf=args.conf,
            imgsz=args.imgsz,
            device=device,
            verbose=False
        )[0]

        best = 0.0

        for box in result.boxes:
            score = float(box.conf.item())
            best = max(best, score)

            x1, y1, x2, y2 = map(
                int, box.xyxy[0].tolist()
            )

            cv2.rectangle(
                frame, (x1, y1), (x2, y2),
                (0, 255, 0), 2
            )

            cv2.putText(
                frame,
                f"Wild Boar {score:.2f}",
                (x1, max(20, y1-10)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 0), 2
            )

        cv2.putText(
            frame,
            f"VISUAL PROMPT: {best:.2f}",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        cv2.imshow("YOLOE Visual CCTV", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

except KeyboardInterrupt:
    pass

finally:
    cap.release()
    cv2.destroyAllWindows()
