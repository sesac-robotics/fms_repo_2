"""Authorized 11-angle retained-ray inequality audit; no physical calibration."""
import argparse,json,math,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument("--input",type=Path,required=True);a=p.parse_args()
rows=[json.loads(line) for line in a.input.open()]
roi=(121.61993769470405,418.2572614107884,339.9376947040498,472.0331950207469)
points=[v for r in rows for v in r["projected_points"]]
def project(bx,by,angle):
 t=math.radians(angle);c=math.cos(t);s=math.sin(t)
 tx=.020+.015*c+.0121*s;tz=.0495+.015*s-.0121*c
 dx=bx-tx;dz=.097-tz;forward=c*dx+s*dz;up=-s*dx+c*dz
 x=-by/forward;y=-up/forward;r=x*x+y*y
 radial=1+.2019558446406074*r-.7991924496968388*r*r+1.3451709032639516*r*r*r
 return (586.3418000554759*(x*radial+2*.01691297724636977*x*y-.005581872461468208*(r+2*x*x))+311.45744625483076,587.8739790918117*(y*radial+.01691297724636977*(r+2*y*y)+2*(-.005581872461468208)*x*y)+262.43959932732633)
out=[]
for angle in range(15,26):
 allpixels=[project(*v["base_xy_m"],angle) for v in points]
 near=[project(*v["base_xy_m"],angle) for v in points if 1.3<=v["base_xy_m"][0]<=1.5]
 def stats(pixels):
  inside=sum(roi[0]<=u<=roi[2] and roi[1]<=v<=roi[3] for u,v in pixels)
  distances=[math.hypot(max(roi[0]-u,0,u-roi[2]),max(roi[1]-v,0,v-roi[3])) for u,v in pixels]
  return dict(n=len(pixels),roi_hits=inside,v_min=min(v for u,v in pixels),v_max=max(v for u,v in pixels),mean_rectangle_distance_px=sum(distances)/len(distances))
 out.append(dict(elevation_deg=angle,all_retained=stats(allpixels),descriptive_forward_bin_1p3_1p5=stats(near)))
print(json.dumps(dict(input_sha256=hashlib.sha256(a.input.read_bytes()).hexdigest(),rows=len(rows),raw_scan_fields_present=any("ranges" in r or "angle_min" in r or "angle_increment" in r for r in rows),sync_true=sum(r["sensor_sync_valid"] for r in rows),objective="mean Euclidean distance outside full rectangle; zero inside; no invented center correspondence",angles=out,physical_verified=False,uncertainty=None),indent=2))
