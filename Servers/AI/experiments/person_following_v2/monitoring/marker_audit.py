"""Audit existing Calibration.project output; no devices, automatic ROI or pass threshold."""
import argparse
import json
import math
from pathlib import Path
from statistics import median


def audit(row, *, x, y, width, uncertainty, roi):
    if not all(math.isfinite(v) for v in (x,width,*roi)) or (y is not None and not math.isfinite(y)) or x<=0 or width<=0 or (uncertainty is not None and (not math.isfinite(uncertainty) or uncertainty<0)):
        raise ValueError('Measured positive forward coordinate/width and nonnegative uncertainty required')
    l,t,r,b=roi
    if not 0<=l<r or not 0<=t<b:raise ValueError('Explicit raw-image ROI required')
    if row.get('sensor_sync_valid') is not True or row.get('current_tf_verified') is not True:
        raise ValueError('Existing synchronization and current TF gates must pass')
    if not row.get('calibration_sha256') or not row.get('frame_id') or not row.get('scan_stamp_ns'):
        raise ValueError('Frame scan and calibration provenance required')
    size=row['image_size']
    if r>size[0] or b>size[1]:raise ValueError('ROI exceeds original array')
    selected=[]
    for point in row['projected_points']:
        u,v=point['pixel'];px,py=point['base_xy_m']
        if not all(math.isfinite(z) for z in (u,v,px,py)):raise ValueError('Nonfinite projection')
        if l<=u<=r and t<=v<=b and px>0:selected.append(point)
    result=dict(frame_id=row['frame_id'],scan_stamp_ns=row['scan_stamp_ns'],
        calibration_sha256=row['calibration_sha256'],operator_roi=list(roi),
        measured_marker=dict(x_m=x,y_m=y,width_m=width,coordinate_uncertainty_m=uncertainty),
        expected_range_m=math.hypot(x,y) if y is not None else None,expected_bearing_rad=math.atan2(y,x) if y is not None else None,
        selected_ray_count=len(selected),physical_calibration_verified=False,
        acceptance_threshold=None,control_readiness=False,
        scope='operator-ROI residuals only; competing/background rays may contaminate')
    if not selected:
        result['status']='no-projected-ray-in-operator-roi';return result
    px=median(p['base_xy_m'][0] for p in selected)
    py=median(p['base_xy_m'][1] for p in selected)
    result.update(status='residuals-only',median_base_xy_m=[px,py],
        x_residual_m=px-x,y_residual_m=py-y if y is not None else None,
        range_residual_m=math.hypot(px,py)-math.hypot(x,y) if y is not None else None,
        bearing_residual_rad=math.atan2(py,px)-math.atan2(y,x) if y is not None else None,
        observed_base_bearing_rad=math.atan2(py,px),
        measured_left=y>uncertainty if uncertainty is not None and y is not None else None,observed_left=py>0,
        projected_pixel_extent=[min(p['pixel'][0] for p in selected),min(p['pixel'][1] for p in selected),
                                max(p['pixel'][0] for p in selected),max(p['pixel'][1] for p in selected)])
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    for name in ('x-m','width-m'):
        p.add_argument('--'+name,type=float,required=True)
    p.add_argument('--y-m',type=float,default=None)
    p.add_argument('--coordinate-uncertainty-m',type=float,default=None)
    p.add_argument('--roi',type=float,nargs=4,required=True,metavar=('LEFT','TOP','RIGHT','BOTTOM'))
    p.add_argument('--operator-confirmed-roi',action='store_true',required=True)
    a=p.parse_args()
    with a.input.open() as source,a.output.open('x') as target:
        for line in source:
            row=json.loads(line)
            target.write(json.dumps(audit(row,x=a.x_m,y=a.y_m,width=a.width_m,
                uncertainty=a.coordinate_uncertainty_m,roi=a.roi))+'\n')

if __name__=='__main__':main()
