import hashlib
from .contracts import Detection


class UltralyticsDetector:
    def __init__(self, config, root, confidence, device, imgsz):
        from ultralytics import YOLO
        weights = root / config["weights"]
        with weights.open("rb") as f:
            digest = hashlib.file_digest(f, "sha256").hexdigest()
        if digest != config["sha256"]:
            raise ValueError(f"Weight SHA256 mismatch: {weights}")
        self.model = YOLO(str(weights), task="detect")
        self.names = dict(self.model.names)
        self.options = dict(conf=confidence, device=device, imgsz=imgsz,
                            verbose=False, save=False, show=False)

    def predict(self, frame_bgr):
        r = self.model.predict(source=frame_bgr, **self.options)[0]
        return [Detection(int(c), self.names[int(c)], float(p), list(map(float, box)))
                for box, c, p in zip(r.boxes.xyxy.cpu().tolist(), r.boxes.cls.cpu().tolist(),
                                     r.boxes.conf.cpu().tolist())]


BACKENDS = {"ultralytics": UltralyticsDetector}


def create_detector(config, root, confidence, device, imgsz):
    return BACKENDS[config["backend"]](config, root, confidence, device, imgsz)
