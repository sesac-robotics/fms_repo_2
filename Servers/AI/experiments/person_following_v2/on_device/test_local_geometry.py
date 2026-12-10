"""Focused actual-calibration/schema/controller checks; no model sweep."""
import argparse
import json
import math
from local_geometry import CalibratedGeometry
from target_observation import TargetObservation
from application import load_module
from assembly import require_local_stream


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--calibration',required=True)
    p.add_argument('--sha256',required=True)
    p.add_argument('--controller-module',required=True)
    a = p.parse_args()
    require_local_stream('http://127.0.0.1:5000/video_feed')
    for url in ('http://192.0.2.10/video_feed','http://example.com/video','0'):
        try: require_local_stream(url)
        except ValueError: pass
        else: raise AssertionError('remote/camera device input accepted')
    geometry = CalibratedGeometry(a.calibration,a.sha256)
    box = [.45,.2,.7,.95]
    assert geometry.estimate(box,640,480)['bearing_rad'] is None
    geometry.verified = True  # Test coordinate math only, not a deployed provenance assertion.
    cx,cy = geometry.K[0,2]/640,geometry.K[1,2]/480
    center = [cx-.01,cy-.01,cx+.01,cy+.01]
    result = geometry.estimate(center,640,480)
    assert abs(result['bearing_rad'])<1e-9 and result['range_m'] is None
    assert geometry.estimate(box,320,320)['bearing_rad'] is None
    right = geometry.estimate([cx+.1,cy-.01,cx+.12,cy+.01],640,480)
    assert right['bearing_rad']<0
    try: CalibratedGeometry(a.calibration,'0'*64)
    except ValueError: pass
    else: raise AssertionError('calibration hash guard')
    module = load_module(a.controller_module,'common_geometry_test')
    LocalController = getattr(module,'LocalController',None) or module.Controller
    controller = LocalController(clock_id='fixture',max_age_ns=100,max_safety_age_ns=100,
        stand_off_m=1,forward_gain=1,max_forward=1,max_turn=1)
    packet = dict(schema_version=1,source='fixture',source_epoch=0,sequence=1,frame_sequence=1,
        capture_clock_id='fixture',capture_time_ns=10,publish_time_ns=11,target_id=1,lock_generation=1,
        status='valid',bbox_xyxy=box,bearing_rad=right['bearing_rad'],range_m=None,confidence=.9)
    observation = TargetObservation.from_packet(packet)
    packet['bbox_xyxy'][0]=0
    assert observation.as_dict()['bbox_xyxy'][0]==.45
    assert controller.receive(observation.as_dict(),12)
    # Pure test evidence, never a real runtime safety assertion.
    safety = module.SafetyEvidence(10,'fixture',100,0,True)
    assert controller.intent(13,safety=safety)==(0.,0.)  # Unknown range must stop even with test safety.
    assert module.NoMotionSink().emit(controller.intent(13,safety=None))==(0.,0.)
    print(json.dumps(dict(calibration_sha256=geometry.sha256,checks='hash/provenance/resolution/bearing-sign/immutable-v1/common-controller-unknown-range-stop',range_m=None,no_motion=True)))


if __name__=='__main__': main()
