"""Operator-confirmed marker phases; no automatic marker/person detection."""
import argparse
import importlib.util
import json
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',required=True)
    p.add_argument('--projection-input',required=True)
    p.add_argument('--audit-module',required=True)
    p.add_argument('--output',required=True)
    a=p.parse_args();plan=json.loads(Path(a.plan).read_text())
    spec=importlib.util.spec_from_file_location('existing_marker_audit',a.audit_module)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    with Path(a.output).open('x') as out:
        for line in Path(a.projection_input).open():
            row=json.loads(line)
            phases=[v for v in plan['phases'] if v['start_frame']<=row['frame_sequence']<=v['end_frame']]
            if len(phases)!=1:continue  # moving/unconfirmed interval omitted explicitly
            phase=phases[0]
            if phase.get('operator_confirmed_roi') is not True:raise ValueError('Operator ROI confirmation required')
            unknown=phase.get('coordinate_uncertainty_m') is None or phase.get('base_origin_confirmed') is not True
            if unknown:
                result=dict(frame_id=row['frame_id'],phase=phase['name'],operator_roi=phase['roi'],
                            width_m=.35,approximate_forward_m=1.40,intended_left_shift_m=.15,
                            coordinate_uncertainty_m=None,status='measurement-uncertainty-or-origin-unconfirmed',
                            physical_calibration_verified=False,control_readiness=False)
            else:
                result=mod.audit(row,x=phase['x_m'],y=phase['y_m'],width=phase['width_m'],
                                 uncertainty=phase['coordinate_uncertainty_m'],roi=phase['roi'])
                result['phase']=phase['name']
            out.write(json.dumps(result)+'\n')


if __name__=='__main__':main()
