from dataclasses import asdict, dataclass, field
from typing import Any
import math

BBox = tuple[float, float, float, float]

@dataclass(frozen=True)
class FramePacket:
    source_id: str
    session_id: str
    frame_id: int
    capture_timestamp: float
    image: Any = field(repr=False, compare=False)
    robot_id: str = 'robot-local'
    camera_id: str = 'camera-0'
    metadata: dict = field(default_factory=dict, repr=False, compare=False)

    def __post_init__(self):
        if not self.source_id or not self.session_id or self.frame_id < 0:
            raise ValueError('nonempty source/session and nonnegative frame_id required')
        if not math.isfinite(self.capture_timestamp):
            raise ValueError('invalid timestamp')

    @property
    def key(self):
        return self.source_id, self.session_id, self.frame_id

    @property
    def image_size(self):
        h, w = self.image.shape[:2]
        return w, h

@dataclass(frozen=True)
class Detection:
    detection_id: int
    bbox: BBox
    object_class: str
    original_class: str
    confidence: float
    model_id: str
    attributes: dict = field(default_factory=dict)
    mask: Any = field(default=None, repr=False, compare=False)

    def __post_init__(self):
        if len(self.bbox) != 4 or not all(math.isfinite(v) for v in self.bbox):
            raise ValueError('finite xyxy required')
        if self.bbox[2] <= self.bbox[0] or self.bbox[3] <= self.bbox[1]:
            raise ValueError('positive box required')
        if not 0 <= self.confidence <= 1:
            raise ValueError('invalid confidence')

@dataclass(frozen=True)
class TrackedObject:
    track_id: str
    frame_id: int
    bbox: BBox
    detection_id: int | None
    tracking_state: str = 'active'
    observed: bool = True

@dataclass(frozen=True)
class InspectionRequest:
    request_id: str
    source_id: str
    session_id: str
    frame_id: int
    image: Any = field(repr=False, compare=False)
    track_id: str | None = None
    kind: str = 'disease'
    # Input pixel -> original-frame pixel affine: x'=sx*x+tx, y'=sy*y+ty.
    transform: tuple[float, float, float, float] = (1., 1., 0., 0.)

    @property
    def frame_key(self):
        return self.source_id, self.session_id, self.frame_id

@dataclass(frozen=True)
class InspectionResult:
    request_id: str
    source_id: str
    session_id: str
    frame_id: int
    model_id: str
    candidates: list[dict]
    status: str = 'ok'
    duration_ms: float = 0.
    track_id: str | None = None
    error: str | None = None
    kind: str = 'disease'
    attributes: dict = field(default_factory=dict)

    def __post_init__(self):
        if self.status not in ('ok','failed','skipped'):
            raise ValueError('unknown inference status')
        for c in self.candidates:
            b=c.get('bbox')
            if not b or len(b)!=4 or not all(math.isfinite(x) for x in b) or b[2]<=b[0] or b[3]<=b[1]:
                raise ValueError('candidate requires finite positive original-frame xyxy')
            if self.kind in ('disease','roi_attribute') and c.get('decision') not in ('disease','suspect','rejected'):
                raise ValueError('unknown candidate decision')

    @property
    def frame_key(self):
        return self.source_id, self.session_id, self.frame_id

def result_for(request, model_id, candidates=None, **kwargs):
    return InspectionResult(request.request_id, request.source_id, request.session_id,
                            request.frame_id, model_id, candidates or [],
                            track_id=request.track_id, kind=request.kind, **kwargs)

@dataclass
class ObjectState:
    object_id: str
    track_id: str
    latest_bbox: BBox
    last_frame: int
    tracking_state: str = 'active'
    ripeness_observations: list = field(default_factory=list)
    disease_observations: list = field(default_factory=list)
    attribute_observations: list = field(default_factory=list)
    inspection_history: list = field(default_factory=list)
    current_state: str = 'uninspected'
    cumulative_alarm: bool = False
    finalized: bool = False
    observations: int = 0

    def to_dict(self):
        return asdict(self)

def json_default(value):
    if hasattr(value,'tolist'):return value.tolist()
    raise TypeError(f'Unsupported JSON value: {type(value).__name__}')
