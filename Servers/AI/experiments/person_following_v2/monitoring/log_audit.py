"""Pure local log audit, never imports ROS/camera/model/network code."""
import argparse
import json
from pathlib import Path
from local_capture import event_bounds


def evaluate_timestamp(record, evidence):
    """Normalized same-frame local_capture metadata + actual decision_ns.

    Evidence must name installed source and hash; flags alone are insufficient.
    No SensorTimestamp name-based assumption or receipt-as-decision fallback.
    """
    required=('frame_id','owner_session','sensor_timestamp_ns','clock_before',
              'decision_clock_sample','decision_monotonic_ns')
    missing=[key for key in required if key not in record]
    if missing:return dict(status='missing-fields',missing=missing)
    if record.get('decision_frame_id')!=record['frame_id'] or record.get('decision_owner_session')!=record['owner_session']:
        return dict(status='frame-identity-unverified')
    documented=bool(evidence.get('installed_source_path') and evidence.get('installed_source_sha256')
                    and evidence.get('sensor_domain')=='CLOCK_BOOTTIME'
                    and evidence.get('boot_id')==record.get('boot_id') and record.get('boot_id'))
    try:
        result=event_bounds(record['sensor_timestamp_ns'],record['clock_before'],
                            record['decision_clock_sample'],record['decision_monotonic_ns'],documented)
    except (KeyError,TypeError,ValueError):return dict(status='invalid-clock-record')
    result.update(frame_id=record['frame_id'],owner_session=record['owner_session'],
                  evidence_source=evidence.get('installed_source_path'),
                  exposure_semantics=evidence.get('exposure_semantics','unknown'))
    # Even documented exposure reference is not timestamp accuracy calibration.
    result['exposure_to_decision_ns']=None
    return result


def audit_geometry(metadata, calibration):
    """Exact provenance compatibility, no guessed crop/plane/intrinsics."""
    geometry=metadata.get('geometry') or {}
    fields=('actual_array_shape','pixel_format','camera_transform','scaler_crop',
            'software_crop','software_resize','rectification')
    missing=[];different=[]
    for key in fields:
        # Explicit None can mean known no transform only with verified manifest.
        if key not in geometry or key not in calibration:
            missing.append(key)
        elif geometry[key]!=calibration[key]:different.append(key)
    for key in ('intrinsics_sha256','distortion_sha256','coordinate_frame',
                'calibration_source_sha256','camera_identity'):
        if not metadata.get(key) or not calibration.get(key):missing.append(key)
        elif metadata[key]!=calibration[key]:different.append(key)
    verified=calibration.get('provenance_verified') is True
    return dict(status='compatible' if verified and not missing and not different else 'unverified',
                missing=missing,mismatch=different,manifest_verified=verified,
                range_authority=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input',type=Path,required=True)
    p.add_argument('--evidence',type=Path,required=True)
    p.add_argument('--calibration',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();e=json.loads(a.evidence.read_text());c=json.loads(a.calibration.read_text())
    with a.input.open() as source,a.output.open('x') as target:
        for line in source:
            row=json.loads(line)
            target.write(json.dumps(dict(frame_id=row.get('frame_id'),timestamp=evaluate_timestamp(row,e),geometry=audit_geometry(row,c)))+'\n')

if __name__=='__main__':main()
