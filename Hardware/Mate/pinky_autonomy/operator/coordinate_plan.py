"""Operator-owned coordinate planning: graph prefixes, swept body and RPP replay."""
import math
import time
from collections import Counter
from rpp_replay import replay_rpp


def inside(p, bounds):
    return bounds[0] <= p[0] <= bounds[2] and bounds[1] <= p[1] <= bounds[3]


def curve(start, target, yaw, reverse, scale=1.0):
    distance = math.dist(start[:2], target)
    if distance < 0.005:
        return []
    bearing = math.atan2(target[1]-start[1], target[0]-start[0])
    offset = math.pi if reverse else 0
    a, z = start[2]+offset, yaw+offset
    if max(abs(math.remainder(bearing-a, math.tau)), abs(math.remainder(bearing-z, math.tau))) > math.radians(85):
        return []
    k = distance*scale/3
    points = (start[:2], (start[0]+k*math.cos(a),start[1]+k*math.sin(a)),
              (target[0]-k*math.cos(z),target[1]-k*math.sin(z)),target)
    out=[]
    n=max(5,math.ceil(distance*max(1,scale)/0.005))
    for i in range(n+1):
        t=i/n;s=1-t
        x,y=(s**3*a+3*s*s*t*b+3*s*t*t*c+t**3*d for a,b,c,d in zip(*points))
        dx,dy=(3*s*s*(b-a)+6*s*t*(c-b)+3*t*t*(d-c) for a,b,c,d in zip(*points))
        out.append((x,y,math.remainder(math.atan2(dy,dx)-offset,math.tau)))
    return out


def plan(start, target, edge, bounds, fit, occ, cfg, yaw=None, allow_reverse=False):
    """Try edge departure points before direct motion. Never rotate in place.

    Bounds are reserved by FMS, in robot map coordinates. All body poses and
    simulated tracking poses must pass the same occupancy checks.
    """
    if not all(math.isfinite(v) for v in (*start,*target,*bounds)):
        raise ValueError('INVALID_COORDINATE')
    if not inside(start,bounds) or not inside(target,bounds):
        raise ValueError('OUTSIDE_RESERVATION')
    deadline=time.monotonic()+8.0
    failures=Counter()
    for reverse in ([False,True] if allow_reverse else [False]):
        prefixes=[]
        if edge:
            a,b=edge[:2],edge[2:]
            length=math.dist(a,b)
            if length>0:
                ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length
                s0=(start[0]-a[0])*ux+(start[1]-a[1])*uy
                st=(target[0]-a[0])*ux+(target[1]-a[1])*uy
                side=abs((start[0]-a[0])*uy-(start[1]-a[1])*ux)
                sign=1 if math.cos(start[2]+reverse*math.pi)*ux+math.sin(start[2]+reverse*math.pi)*uy>=0 else -1
                heading=math.atan2(uy*sign,ux*sign)-reverse*math.pi
                if side<=0.07 and abs(math.remainder(heading-start[2],math.tau))<=math.radians(20):
                    samples=[length*i/max(1,math.ceil(length/0.05)) for i in range(math.ceil(length/0.05)+1)]
                    for s in sorted(samples,key=lambda s:abs(s-st)):
                        if (s-s0)*sign<0.04: continue
                        point=(a[0]+ux*s,a[1]+uy*s)
                        prefix=curve(start,point,heading,reverse)
                        if prefix: prefixes.append(prefix)
        prefixes.append([start])
        for prefix in prefixes:
            if time.monotonic()>deadline: raise ValueError('PLANNING_BUDGET '+str(dict(failures)))
            at=prefix[-1]
            bearing=math.atan2(target[1]-at[1],target[0]-at[0])-reverse*math.pi
            ends=[yaw] if yaw is not None else ([at[2]] if edge else [bearing,at[2]])
            for end in ends:
                for scale in (1.0,1.7):
                    tail=curve(at,target,end,reverse,scale)
                    if not tail: failures['HEADING']+=1;continue
                    poses=prefix[:-1]+tail
                    if len(poses)>1200 or any(not inside(p,bounds) for p in poses):
                        failures['OUTSIDE_RESERVATION']+=1;continue
                    if any(abs(math.remainder(q[2]-p[2],math.tau))>math.radians(16) for p,q in zip(poses,poses[1:])):
                        failures['CURVATURE']+=1;continue
                    if not fit.fits_path(poses): failures['MAP_COLLISION']+=1;continue
                    replay=replay_rpp(poses,start_pose=start,cfg=cfg,occ_map=occ,reverse_mode=reverse)
                    if not replay.ok or replay.sign_flips or any(not inside(p,bounds) for p in replay.trajectory):
                        failures['TRACKING_REPLAY']+=1;continue
                    return poses,reverse,{'departure':prefix[-1][:2], 'attempts':dict(failures)}
    if edge:
        return plan(start,target,None,bounds,fit,occ,cfg,yaw=yaw,allow_reverse=allow_reverse)
    raise ValueError('NO_SAFE_COORDINATE_PATH '+str(dict(failures)))
