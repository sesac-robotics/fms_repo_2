"""Validated local handoff to existing Fusion; never opens devices or enables control."""
import hashlib
import json
import math
from log_audit import audit_geometry


def rigid(translation, quaternion):
    x,y,z,w=quaternion
    if not all(math.isfinite(v) for v in (*translation,*quaternion)) or abs(x*x+y*y+z*z+w*w-1)>1e-6:
        raise ValueError('Invalid rigid transform')
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),translation[0]],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),translation[1]],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y),translation[2]],
            [0.,0.,0.,1.]]


def compose(a,b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inverse(a):
    r=[[a[j][i] for j in range(3)] for i in range(3)]
    return [r[i]+[-sum(r[i][k]*a[k][3] for k in range(3))] for i in range(3)]+[[0.,0.,0.,1.]]


def audit_tf_file(path, expected_sha256):
    raw=path.read_bytes();digest=hashlib.sha256(raw).hexdigest()
    if digest!=expected_sha256:raise ValueError('TF evidence hash mismatch')
    data=json.loads(raw)
    lookups={(r['target'],r['source']):r for r in data['lookups']}
    lidar=lookups['base_link','rplidar_link'];camera=lookups['base_link','front_camera_link']
    b_l=rigid(lidar['translation'],lidar['quaternion_xyzw'])
    b_c=rigid(camera['translation'],camera['quaternion_xyzw'])
    return dict(sha256=digest,base_from_scan=b_l,camera_from_scan=compose(inverse(b_c),b_l),
                convention='p_target = T_target_from_source @ p_source',
                physical_calibration_verified=data.get('physical_calibration_verified') is True,
                scope='recorded-static-runtime-TF-only-not-current-live-or-physical-calibration')


class ExistingFusionRoute:
    """Pass an already-created persistent local Fusion with its existing buffer.

    Never substitutes recorded W3 transforms into a current scan. Current scan
    TF/time must arrive from the existing local source. Fusion config gates and
    ambiguity/continuity rules remain untouched; static fallback must be off.
    """
    def __init__(self,fusion,calibration_manifest):
        self.fusion=fusion;self.manifest=calibration_manifest
        if getattr(fusion,'static',None) is not None:
            raise ValueError('Recorded/candidate static fallback must remain disabled')

    def observe(self,frame,metadata,box,rivals,track_id,*,physical_calibration_verified=False):
        result=dict(range_m=None,bearing_rad=None,status='unverified',motion_authority=False)
        geometry=audit_geometry(metadata,self.manifest);result['geometry_audit']=geometry
        if geometry['status']!='compatible' or not physical_calibration_verified:
            result['reason']='physical_calibration_or_geometry_unverified';return result
        if box is None or track_id is None:
            result['reason']='target_unavailable';return result
        matched=self.fusion.match(frame)
        scan,delta,reason,_=matched
        if scan is None or reason or scan.camera_from_scan is None or scan.base_from_scan is None:
            result['reason']=reason or 'current_tf_or_scan_unavailable';return result
        if scan.frame_id!=self.fusion.cfg['scan_frame']:
            result['reason']='scan_frame_mismatch';return result
        fields,timing,age=self.fusion.evaluate(frame,box,rivals,track_id,matched)
        result.update(fusion_fields=fields,timing=timing,scan_age=age)
        if fields.get('fusion_reason') is not None or not fields.get('sensor_sync_valid'):
            result['reason']=fields.get('fusion_reason') or 'sensor_sync_invalid';return result
        x,y=fields.get('target_x_m'),fields.get('target_y_m')
        if x is None or y is None or not all(math.isfinite(v) for v in (x,y)) or x<=0:
            result['reason']='no_confirmed_current_position';return result
        result.update(status='associated-diagnostic-only',range_m=math.hypot(x,y),bearing_rad=math.atan2(y,x),
                      frame_id=self.fusion.cfg['base_frame'],scan_delta=delta)
        return result


if __name__=='__main__':
    import argparse
    from pathlib import Path
    p=argparse.ArgumentParser();p.add_argument('--tf-evidence',type=Path,required=True)
    p.add_argument('--sha256',required=True);a=p.parse_args()
    print(json.dumps(audit_tf_file(a.tf_evidence,a.sha256),indent=2))
