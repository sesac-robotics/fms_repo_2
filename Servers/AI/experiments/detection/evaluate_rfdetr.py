
import time

import cv2
import numpy as np
import torch

from rfdetr import RFDETRNano
from evaluate_yolo import main as evaluate


# ==========================================
# YOLO-compatible output
# ==========================================

class RFDETRBoxes:

    def __init__(self, boxes, scores):
        self.xyxy = torch.as_tensor(
            boxes, dtype=torch.float32
        ).reshape(-1, 4)

        self.conf = torch.as_tensor(
            scores, dtype=torch.float32
        ).reshape(-1)

        # Normalize person class ID to YOLO format
        self.cls = torch.zeros(
            len(self.conf), dtype=torch.float32
        )

    def __len__(self):
        return len(self.conf)


class RFDETRResult:

    def __init__(self, frame, boxes, scores, inference_ms):
        self.orig_img = frame

        self.boxes = RFDETRBoxes(boxes, scores)

        self.names = {0: "person"}

        self.speed = {
            "inference": inference_ms
        }

    def plot(self, *args, **kwargs):

        image = self.orig_img.copy()

        for bbox, score in zip(
            self.boxes.xyxy,
            self.boxes.conf
        ):
            x1, y1, x2, y2 = map(
                int, bbox.tolist()
            )

            label = f"person {score.item():.2f}"

            cv2.rectangle(
                image,
                (x1, y1),
                (x2, y2),
                (0, 255, 0),
                2
            )

            cv2.putText(
                image,
                label,
                (x1, max(15, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                1,
                cv2.LINE_AA
            )

        return image


# ==========================================
# RF-DETR Adapter
# ==========================================

class RFDETRAdapter:

    PERSON_CLASS_ID = 1

    def __init__(self, weights):

        if weights != "rfdetr-nano":
            raise ValueError(
                f"Unsupported model: {weights}"
            )

        self.weights = weights
        self.model = None
        self.device = None
        self.imgsz = None

        self.inference_ms = None
        self.forward_start = None

        self.names = {0: "person"}

    def synchronize(self):

        if self.device.type == "cuda":
            torch.cuda.synchronize(self.device)

    def before_forward(self, module, inputs):

        self.synchronize()
        self.forward_start = time.perf_counter()

    def after_forward(self, module, inputs, output):

        self.synchronize()

        self.inference_ms = (
            time.perf_counter() - self.forward_start
        ) * 1000

    def set_device(self, device):

        device = str(device)

        if device.isdigit():
            device = f"cuda:{device}"

        elif device == "cuda":
            device = "cuda:0"

        target_device = torch.device(device)

        if self.model is not None:
            if self.device != target_device:
                raise ValueError(
                    "Changing device after loading "
                    "is not supported."
                )
            return

        self.device = target_device

        print(f"Loading model: {self.weights}")
        print(f"Device: {self.device}")

        self.model = RFDETRNano(
            device=str(self.device)
        )

        # Underlying PyTorch network
        network = self.model.model.model
        network.eval()

        # Measure model forward separately
        self.pre_hook = network.register_forward_pre_hook(
            self.before_forward
        )

        self.post_hook = network.register_forward_hook(
            self.after_forward
        )

        total_params = sum(
            p.numel() for p in network.parameters()
        )

        print(
            f"Parameters: {total_params / 1e6:.2f}M"
        )

        print("Native input size: 384")
        print("Pretrained weights loaded")

    @torch.inference_mode(False)
    @torch.no_grad()
    def predict(
        self,
        frame,
        imgsz=384,
        conf=0.25,
        classes=None,
        device=0,
        verbose=False,
        **kwargs
    ):

        self.set_device(device)

        imgsz = int(imgsz)

        if imgsz <= 0 or imgsz % 32 != 0:
            raise ValueError(
                "RF-DETR Nano input size must be "
                "a positive multiple of 32."
            )

        if imgsz != self.imgsz:
            self.imgsz = imgsz
            print(f"Input size updated: {imgsz}")

        # OpenCV BGR -> RGB
        rgb = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2RGB
        )

        self.inference_ms = None

        detections = self.model.predict(
            rgb,
            threshold=float(conf),
            shape=(imgsz, imgsz),
            include_source_image=False
        )

        if self.inference_ms is None:
            raise RuntimeError(
                "Model forward timing hook was not called."
            )

        # RF-DETR COCO person class is 1
        mask = (
            detections.class_id == self.PERSON_CLASS_ID
        )

        boxes = detections.xyxy[mask].copy()
        scores = detections.confidence[mask].copy()

        height, width = frame.shape[:2]

        boxes[:, [0, 2]] = np.clip(
            boxes[:, [0, 2]], 0, width - 1
        )

        boxes[:, [1, 3]] = np.clip(
            boxes[:, [1, 3]], 0, height - 1
        )

        result = RFDETRResult(
            frame=frame,
            boxes=boxes,
            scores=scores,
            inference_ms=self.inference_ms
        )

        return [result]


# ==========================================
# Entry point
# ==========================================

if __name__ == "__main__":

    evaluate(
        model_factory=RFDETRAdapter
    )
