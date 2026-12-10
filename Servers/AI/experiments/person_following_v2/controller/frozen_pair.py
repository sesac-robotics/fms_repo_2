"""Immutable full scan paired at owned-frame receipt, before ROI waiting."""
import json,time,math
from dataclasses import dataclass

@dataclass(frozen=True)
class FrozenPair:
    wire:str
    @classmethod
    def capture(cls,image,metadata,buffer,measurement):
        before=time.monotonic_ns()
        with buffer.condition:
            scan=buffer.scans[-1] if buffer.scans else None
            if scan is None:raise ValueError('No actual scan at capture')
            ranges=[v if math.isfinite(v) else ('+inf' if v>0 else '-inf' if v<0 else 'nan') for v in scan.ranges]
            data=dict(frame_id=metadata['frame_id'],owner_session=metadata['owner_session'],image_size=[image.shape[1],image.shape[0]],raw_metadata=metadata,measurement=measurement,
                      scan=dict(stamp_ns=scan.stamp_ns,receive_ns=scan.receive_ns,received_monotonic_s=scan.received,frame_id=scan.frame_id,angle_min=scan.angle_min,angle_increment=scan.angle_increment,range_min=scan.range_min,range_max=scan.range_max,scan_time=scan.scan_time,time_increment=scan.time_increment,ranges=ranges,
                                camera_from_scan=None if scan.camera_from_scan is None else scan.camera_from_scan.tolist(),base_from_scan=None if scan.base_from_scan is None else scan.base_from_scan.tolist()),
                      snapshot_before_ns=before,snapshot_after_ns=time.monotonic_ns(),sensor_sync_valid=False,sensor_capture_to_scan_uncertainty_ns=None,physical_calibration_verified=False,control_readiness=False,
                      association='latest scan frozen BEFORE ROI; local ingress diagnostic only')
            wire=json.dumps(data,allow_nan=False,default=str)
        return cls(wire)
    def confirmed(self,ack):
        data=json.loads(self.wire)
        if not ack.get('saved') or ack['frame_sequence']!=data['frame_id']:raise ValueError('Durable same-frame ACK required')
        data['operator_confirmation']=ack
        return data

def validate_plan(plan):
    phases=plan['phases']
    if len(phases)!=2:raise ValueError('Exactly two explicit distances required')
    for phase in phases:
        x=phase['forward_m']
        if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Measured forward distance required')
        if 'forward_uncertainty_m' not in phase or 'lateral_m' not in phase:raise ValueError('Unknown values must be explicit null')
    if phases[0]['forward_m']==phases[1]['forward_m']:raise ValueError('Different actual distances required')
