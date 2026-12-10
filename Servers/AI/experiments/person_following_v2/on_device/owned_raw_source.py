"""Explicit W2 module-path consumer. Importing/constructing opens no device."""
import copy
import hashlib
from pathlib import Path
import sys
import threading
import time
from application import load_module


def metadata_copy(value):
    """Snapshot native libcamera values without pickle/deepcopy assumptions."""
    if isinstance(value,dict): return {k:metadata_copy(v) for k,v in value.items()}
    if isinstance(value,list): return [metadata_copy(v) for v in value]
    if isinstance(value,tuple): return tuple(metadata_copy(v) for v in value)
    if value is None or isinstance(value,(str,int,float,bool)): return value
    return dict(native_type=type(value).__module__+'.'+type(value).__name__,representation=str(value),
        attributes={k:getattr(value,k) for k in ('hflip','vflip','transpose','x','y','width','height')
                    if hasattr(value,k) and isinstance(getattr(value,k),(str,int,float,bool))})


class OwnedRawSource:
    def __init__(self,module_path,seconds,frame_limit,confirm_exclusive_owner=False,
                 camera_factory=None,transform_factory=None):
        if not confirm_exclusive_owner:
            raise ValueError('explicit coordinator single-owner takeover assertion required')
        self.path = Path(module_path).resolve(strict=True)
        self.module_sha256 = hashlib.sha256(self.path.read_bytes()).hexdigest()
        # W2 imports sibling timestamps.py. Inject its existing directory only
        # while importing; do not copy/edit peer sources or permanently alter path.
        sys.path.insert(0,str(self.path.parent))
        try: self.module = load_module(self.path,'owned_raw_capture')
        finally: sys.path.pop(0)
        self.capture = self.module.LocalCapture(camera_factory,transform_factory)
        self.seconds,self.frame_limit = seconds,frame_limit
        self.error = None
        self.thread = threading.Thread(target=self._produce,daemon=True)

    def _produce(self):
        try: self.capture.produce(self.seconds,self.frame_limit)
        except BaseException as error: self.error = repr(error)

    def start(self):
        self.thread.start()

    def take(self):
        frame = self.capture.latest.take()
        if frame is None: return None
        metadata = metadata_copy(frame.metadata)
        geometry = metadata['geometry']
        if not metadata.get('array_owned_copy') or list(frame.image.shape)!=geometry['actual_array_shape']:
            raise ValueError('owned same-request image/metadata mismatch')
        actual = metadata.get('actual_camera_configuration',{})
        main = actual.get('main',{})
        # Picamera2 RGB888 yields BGR byte layout. Require actual reported format;
        # do not infer it merely from requested settings or swap channels blindly.
        if geometry.get('pixel_format')!='RGB888' or main.get('format')!='RGB888':
            raise ValueError('unverified actual pixel format')
        h,w = frame.image.shape[:2]
        if tuple(main.get('size',()))!=(w,h): raise ValueError('actual size mismatch')
        metadata['consumer_image_convention'] = dict(layout='HWC-BGR-uint8',
            basis='actual Picamera2 RGB888 byte-layout contract; requires hardware color verification',
            channel_order_hardware_verified=False,software_crop=None,software_resize=None,
            rectification=None,detector_letterbox='320x320 internal; boxes inverted to original array',
            calibration_geometry_verified=False)
        return frame.image,metadata

    def diagnostic(self,metadata,decision_ns):
        # Actual unknown domain is not upgraded by SensorTimestamp's name.
        result = self.module.event_bounds(metadata['sensor_timestamp_ns'],metadata['clock_before'],
            self.module.clocks(),decision_ns,domain_verified=False)
        result.update(module_sha256=self.module_sha256,sensor_uncertainty_ns=metadata.get('sensor_uncertainty_ns'),
                      exposure_latency_claimed=False,decision_monotonic_ns=decision_ns)
        return result

    def close(self):
        self.capture.stop.set()
        self.thread.join(timeout=2.5)
        if self.thread.is_alive(): raise RuntimeError('capture thread did not release; coordinator must verify owner exit')
