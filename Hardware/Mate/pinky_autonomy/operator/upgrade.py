"""050 candidate. Helpers are pure and do not issue velocity commands."""
import functools
import math
import yaml
import path_plan as pp
import rpp_replay as rr

@functools.lru_cache(4)
def controller_params(path, key):
    with open(path,encoding='utf-8') as file:
        data=yaml.safe_load(file)
    server=data['controller_server']['ros__parameters']
    ctl=server[key]
    goal=server['general_goal_checker']
    progress=server['progress_checker']
    smooth=data['velocity_smoother']['ros__parameters']
    return dict(v=ctl['desired_linear_vel'],look_min=ctl['min_lookahead_dist'],
                look_max=ctl['max_lookahead_dist'],look_time=ctl['lookahead_time'],
                reverse=ctl['allow_reversing'],rotate=ctl['use_rotate_to_heading'],
                reg_radius=ctl['regulated_linear_scaling_min_radius'],
                reg_min=ctl['regulated_linear_scaling_min_speed'],
                approach=ctl['approach_velocity_scaling_dist'],
                approach_min=ctl['min_approach_linear_velocity'],
                search=ctl['max_robot_pose_search_dist'],
                xy_tol=goal['xy_goal_tolerance'],yaw_tol=goal['yaw_goal_tolerance'],
                progress_time=progress['movement_time_allowance'],
                progress_radius=progress['required_movement_radius'],
                max_lin_accel=smooth['max_accel'][0],max_ang_accel=ctl['max_angular_accel'],
                w_max=smooth['max_velocity'][2],collision_check=False)

@functools.lru_cache(600)
def predict(path,controller,points,pose):
    return rr.replay_rpp(points,pose,controller_params(path,controller))

def choose(path,controller,points,pose,fit):
    """Use the slow profile only for a predicted stall with a viable alternative."""
    if not path or controller!='FollowPathGraph' or not fit or pose is None:
        return controller
    coords=tuple(map(tuple,points))
    start=tuple(pose)
    basic=predict(path,controller,coords,start)
    if basic.ok or basic.code!=105 or not fit.fits_path(coords):
        return controller
    slow='FollowPathGraphSlow'
    trial=predict(path,slow,coords,start)
    if (trial.ok and math.dist(trial.trajectory[-1][:2],coords[-1][:2])<=.05
            and fit.fits_path(trial.trajectory)):
        return slow
    return controller

def shift_stop(pts,side):
    """Smooth lateral shift on approach. Final reference stays inside the 5 cm disc."""
    (x,y),(gx,gy)=pts[-2:]
    if side*(gx-x)<.28 or abs(gy-y)>.07:
        return None
    out=[]
    for i in range(31):
        f=i/30
        out.append((x+f*(gx+side*.028-x), y+(gy+.038-y)*f*f*(3-2*f)))
    return pp.with_yaw(out)

def staged(fit,pose,goal):
    """Find a short diagonal before the final turn. Never send a blind right angle."""
    x,y,h=pose
    sign=1 if math.cos(h)>0 else -1
    if not fit or not .15<goal[1]-y<.30 or abs(goal[0]-x)>.09:
        return None
    for degrees in [33,31,35,29,37,27,39,25,23,21]:
        a=math.radians(degrees if sign==1 else 180-degrees)
        if not pp.sweep_ok(fit,x,y,h,a,1):
            continue
        for d in [.102,.096,.108,.09,.114,.084,.12,.078,.072]:
            if diagonal_ok(fit,(x,y,a),d,goal):
                return a,d
    return None

def diagonal_ok(fit,pose,d,goal):
    x,y,a=pose
    z=(x+d*math.cos(a),y+d*math.sin(a))
    b=math.atan2(goal[1]-z[1],goal[0]-z[0])
    return (abs(z[0]-goal[0])<=.085 and pp.sweep_ok(fit,*z,a,b,1)
            and fit.fits_path(pp.with_yaw(pp.dense_path([(x,y),z],step=.005)))
            and fit.fits_path(pp.with_yaw(pp.dense_path([z,goal],step=.005))))

def straight_back(fit,pose,via,next_point):
    """Reverse along the commanded first edge only, not the fillet leading past it."""
    if not fit or math.dist(via,pose[:2])<.11:
        return None
    a=pp.wrap(math.atan2(via[1]-pose[1],via[0]-pose[0])+math.pi)
    b=math.atan2(next_point[1]-via[1],next_point[0]-via[0])
    if abs(pp.wrap(a-pose[2]))>.32:
        return None
    back=[(x,y,a) for x,y in pp.dense_path([pose[:2],via])]
    if fit.fits_path(back) and pp.sweep_ok(fit,*via,a,b):
        return 0,back
    return None
