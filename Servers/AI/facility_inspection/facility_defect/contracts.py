from dataclasses import dataclass
from typing import Protocol

SCHEMA_VERSION = "1.1"


@dataclass(frozen=True)
class Detection:
    class_id: int
    defect_type: str
    confidence: float
    bbox_xyxy: list[float]
    track_id: str | None = None


class Detector(Protocol):
    names: dict[int, str]

    def predict(self, frame_bgr) -> list[Detection]: ...
