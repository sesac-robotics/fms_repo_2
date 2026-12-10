"""Build task copy of existing W1 assembly; no camera/model execution."""
import argparse,ast,json,shutil
from pathlib import Path
from frozen_pair import validate_plan

def main():
 p=argparse.ArgumentParser();p.add_argument('--w1-source',required=True);p.add_argument('--output',required=True);p.add_argument('--plan',required=True)
 a=p.parse_args();plan=json.loads(Path(a.plan).read_text());validate_plan(plan)
 src=Path(a.w1_source);out=Path(a.output);out.mkdir(exist_ok=False)
 for file in src.glob('*.py'):shutil.copy2(file,out/file.name)
 s=(out/'assembly.py').read_text()
 needle="confirmation=marker_callback(frame,phase=requested,"
 if s.count(needle)!=1:raise ValueError('W1 owned-frame callback seam changed')
 prefix="from frozen_pair import FrozenPair\n                            import os\n                            plan=json.loads(Path(os.environ['PFV2_DISTANCE_PLAN']).read_text())\n                            measurement=next(v for v in plan['phases'] if v['name']==requested)\n                            frozen=FrozenPair.capture(frame,raw_metadata,range_hook.buffer,measurement)\n                            (output/('full-pair-'+requested+'.json')).write_text(frozen.wire)\n                            "
 s=s.replace(needle,prefix+needle)
 needle2="marker_confirmed.add(requested)"
 s=s.replace(needle2,"(output/('confirmed-pair-'+requested+'.json')).write_text(json.dumps(frozen.confirmed(confirmation)))\n                            "+needle2)
 ast.parse(s);(out/'assembly.py').write_text(s)
 shutil.copy2(Path(__file__).with_name('frozen_pair.py'),out/'frozen_pair.py')
 print('Staged existing assembly with pre-ROI full snapshot; no acquisition')

if __name__=='__main__':main()
