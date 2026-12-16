import cv2
import torch
import time
from ultralytics import YOLOE

# Device
device = 0 if torch.cuda.is_available() else "cpu"
print("Device:", device)

# YOLOE model
model = YOLOE("yoloe-11s-seg.pt")

# Text prompts
names = [
    "person",
    "chair",
    "bottle",
    "cardboard box",
    "basket",
    "strawberry",
    "cell phone"
]

model.set_classes(names, model.get_text_pe(names))

# USB camera
cap = cv2.VideoCapture("/dev/video2", cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

if not cap.isOpened():
    raise RuntimeError("Camera open failed")

print("YOLOE CCTV START")
print("Press Q to exit")

try:
    while True:
        start = time.perf_counter()

        ret, frame = cap.read()
        if not ret:
            print("Camera frame failed")
            break

        # Rotate upside-down camera image
        frame = cv2.rotate(frame, cv2.ROTATE_180)

        # YOLOE inference
        results = model.predict(
            frame,
            conf=0.30,
            imgsz=640,
            device=device,
            verbose=False
        )

        # Draw bounding boxes and masks
        output = results[0].plot()

        fps = 1.0 / max(time.perf_counter() - start, 0.001)
        count = len(results[0].boxes)

        cv2.putText(
            output, f"FPS: {fps:.1f}",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        cv2.putText(
            output, f"Objects: {count}",
            (10, 55),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        cv2.imshow("YOLOE AI CCTV", output)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    cap.release()
    cv2.destroyAllWindows()
