"""Numeric actual-artifact audit, no camera/model imports."""
import json,math,argparse,hashlib
from pathlib import Path

def main():
 p=argparse.ArgumentParser();p.add_argument('--input',type=Path,required=True);a=p.parse_args()
 points=[];near=[];errors=[];horizontal=[];rows=0;sync=0;tf=0;overlap=0;duplicate=0
 # Exact supplied K/D, unchanged; used only to cross-check exported arithmetic.
 fx,fy,cx,cy=586.3418000554759,587.8739790918117,311.45744625483076,262.43959932732633
 k1,k2,p1,p2,k3=.2019558446406074,-.7991924496968388,.01691297724636977,-.005581872461468208,1.3451709032639516
 with a.input.open() as source:
  for line in source:
   row=json.loads(line);rows+=1;sync+=row['sensor_sync_valid'];tf+=row['current_tf_verified']
   roi=[121.61993769470405,418.2572614107884,339.9376947040498,472.0331950207469];ids=[]
   for pt in row['projected_points']:
    u,v=pt['pixel'];bx,by=pt['base_xy_m'];ids.append(pt['scan_index']);points.append((u,v,bx,by))
    if roi[0]<=u<=roi[2]:horizontal.append((u,v,bx,by))
    if roi[0]<=u<=roi[2] and roi[1]<=v<=roi[3]:overlap+=1
    # base z=.097 for this planar scan, camera position(.035,0,.0374).
    # Optical once: (-base_y,-.0596,base_x-.035).
    x,y=-by/(bx-.035),-.0596/(bx-.035);r=x*x+y*y
    scale=1+k1*r+k2*r*r+k3*r*r*r
    pu=fx*(x*scale+2*p1*x*y+p2*(r+2*x*x))+cx
    pv=fy*(y*scale+p1*(r+2*y*y)+2*p2*x*y)+cy
    errors.append(math.hypot(pu-u,pv-v))
    if 1.3<=bx<=1.5:near.append((u,v,bx,by))
   duplicate+=len(ids)-len(set(ids))
 def ext(values):
  return dict(count=len(values),u=[min(x[0] for x in values),max(x[0] for x in values)],v=[min(x[1] for x in values),max(x[1] for x in values)],base_x=[min(x[2] for x in values),max(x[2] for x in values)],base_y=[min(x[3] for x in values),max(x[3] for x in values)]) if values else dict(count=0)
 print(json.dumps(dict(sha256=hashlib.sha256(a.input.read_bytes()).hexdigest(),rows=rows,sync_true=sync,tf_true=tf,roi_intersections=overlap,duplicate_indices_within_row=duplicate,all=ext(points),horizontal_roi=ext(horizontal),forward_1p3_to_1p5_diagnostic_bin=ext(near),max_reprojection_pair_error_px=max(errors)),indent=2))
if __name__=='__main__':main()
