"""Person mode options (OPTIONS) and speed caps. Meaning of each: SPEC_common.md H.
Units m, s, rad; box sizes are fractions of the frame. Any option can be set on the command line (--max-lin 0.06)."""
import argparse
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODEL = HERE / 'yolo26n_ncnn_model'
OPTIONS = dict(
    # FOLLOW: box height -> forward, box center -> turn
    stop_height=0.75, height_deadband=0.03, max_lin=0.08, k_lin=0.5, max_ang=0.3, k_ang=1.0, center_deadband=0.05,
    # target: distance, detection, re-identification
    person_height=1.7, fx=634., fy=634., conf_lock=0.25, conf_track=0.15, max_aspect=9., relock_min_h=0.2,
    reid_thresh=15., max_goal=5.0, last_full_s=3.0,
    # lost -> PURSUE -> SEARCH
    grace_s=0.5, near_lost=0.5, arrive_dist=0., goal_tol=0.15, pursue_timeout=15., stuck_s=6.,
    search_deg=360., search_ang=0.35, search_timeout=0.,
    # obstacles (LiDAR) and the robot body (Pinky basic, no basket: m from the wheel axle)
    front_deg=20., stop_dist=0.35, hard_stop=0.15, vfh_look=1.0, robot_radius=0.13, vfh_margin=0.07,
    lidar_yaw=math.pi, follow_dev=25., turn_margin=0.01,
    body_front=0.042, body_rear=0.076, body_half=0.077, lidar_x=-0.017,
    camera_x=0.035,     # camera ahead of the wheel axle (wiki front_camera_link, not measured): distances start there
    # io
    fms=0,        # robot number N: the FM AI server finds the target, sightings come in /mateN/follow_cmd (fms_link.py),
                  # no camera / YOLO on the robot; 0 = off, run alone with our own camera
    fms_period=0.05,   # --fms loop period s (no camera frames to pace it)  [Claude 임시값]
    ns='',        # topic prefix for scan/odom/cmd_vel, e.g. /mate2 when the robot runs the team bringup
    seconds=0., frame_timeout=0.3, scan_topic='/scan', odom_topic='/odom', cmd_topic='/cmd_vel', view=0,
    model_dir=str(MODEL if MODEL.exists() else Path.home() / 'yolo26n_ncnn_model'))

def parse(argv=None):
    p = argparse.ArgumentParser(description='Pinky person follower (alone: dry run unless --drive; '
                                            '--fms N: drives unless --dry-run)')
    p.add_argument('--mode', choices=['person'], default='person')    # this folder: person mode only
    p.add_argument('--drive', action='store_true', help='publish /cmd_vel (default alone; --fms N drives anyway)')
    p.add_argument('--dry-run', action='store_true', help='never publish, even with --fms N')
    p.add_argument('--distance-mode', choices=['auto', 'camera'], default='auto', help='camera: box height only')
    for k, v in OPTIONS.items():
        p.add_argument('--' + k.replace('_', '-'), type=type(v), default=v)
    a = p.parse_args(argv)
    if a.drive and a.dry_run:
        p.error('--drive and --dry-run together')
    # With the FM the program waits for START, so it drives by default (FM START is the go signal).
    a.drive = (a.drive or a.fms > 0) and not a.dry_run
    if a.ns:
        a.scan_topic, a.odom_topic, a.cmd_topic = (a.ns.rstrip('/') + t for t in (a.scan_topic, a.odom_topic, a.cmd_topic))
    if not (0 < a.max_lin <= 0.10 and 0 <= a.max_ang <= 0.5 and 0 < a.search_ang <= 0.5):
        sys.exit('speed cap: max-lin <= 0.10, max-ang <= 0.5')
    return a
