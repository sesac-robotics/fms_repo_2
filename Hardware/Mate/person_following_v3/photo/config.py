"""Photo mode options: base values (OPTIONS) with the photo values on top (PHOTO), speed caps. Always moves with Nav2.
Meaning of each: SPEC_common.md H.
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
    # Optional photo pursuit cap; other three options require photo + FM. Zero disables each.
    pursue_max_lin=0., pursue_hold=0, yield_wait=0, depth_reason=0,
    search_deg=360., search_ang=0.35, search_timeout=0.,
    nav_period=0.5, nav_move=0.05,      # photo FOLLOW: resend the Nav2 goal at most every nav_period s, if moved nav_move m
    # obstacles (LiDAR) and the robot body (Pinky basic, no basket: m from the wheel axle)
    front_deg=20., stop_dist=0.35,
    lidar_yaw=math.pi, follow_dev=25., turn_margin=0.01,
    body_front=0.042, body_rear=0.076, body_half=0.077, lidar_x=-0.017,
    camera_x=0.035,     # camera ahead of the wheel axle (wiki front_camera_link, not measured): distances start there
    # io
    fms=0,        # robot number N: the FM AI server finds the target, sightings come in /mateN/follow_cmd (fms_link.py),
                  # no camera / YOLO on the robot; 0 = off, run alone with our own camera
    fms_period=0.05,   # --fms loop period s (no camera frames to pace it)  [Claude 임시값]
    ns='',        # topic prefix for scan/odom/cmd_vel, e.g. /mate2 when the robot runs the team bringup
    team_nav2=0,  # 1: photo goals go to the team Nav2 (<ns>/navigate_to_pose, <ns>/spin), which drives cmd_vel itself;
                  # we publish only our own in-place turn and the zeros after it (main.TeamGate). 0: own nav_map.launch.py
    no_turn=0,    # 1: never turn in place (basket robots: team nav2_basket has no Spin and no rotate-to-heading).
                  # Close: stand still instead of turning to the card; lost: WAIT + lost at once instead of a search
                  # turn (the worker uses [추종 중단] / [추종 재개]); no Spin server needed to start
    hybrid_follow=-1,  # auto: FM + team Nav2; 0: original Nav2-only follow; 1: direct follow + collision monitor
    seconds=0., frame_timeout=0.3, scan_topic='/scan', odom_topic='/odom', cmd_topic='/cmd_vel', view=0,
    model_dir=str(MODEL if MODEL.exists() else Path.home() / 'yolo26n_ncnn_model'))

# photo mode (farmer card, person 9.1 cm, on the saved 2.4 x 2.65 m map, moving with Nav2): only what differs.
# stop_height 0.55 = stop 0.22 m from the camera (12-15, was 0.48 = 0.25 m)  [Claude 임시값, 사용자 확인 필요]
# measured (SPEC_photo.md): whole card in view down to 20 cm, cut below; +2 cm for camera tilt / Nav2 tolerance.
# (theory 17.9 cm: camera 6.5 cm high, pitch 0, 2 % edge.) Candidates 0.55 = 22 cm / 0.48 = 25 cm.
PHOTO = dict(
    person_height=0.091, distance_mode='camera', max_goal=1.0, max_aspect=0.8, relock_min_h=0.15,
    conf_lock=0.35, conf_track=0.25, stop_height=0.55, max_lin=0.05, k_lin=0.3, near_lost=0.2, goal_tol=0.03,
    stop_dist=0.12)   # goal_tol 0.06 -> 0.03: 12-17 user (PURSUE arrives within 3 cm)


def parse(argv=None):
    p = argparse.ArgumentParser(description='Pinky photo-card follower (alone: dry run unless --drive; '
                                            '--fms N: drives unless --dry-run)')
    p.add_argument('--mode', choices=['photo'], default='photo')      # this folder: photo mode only
    p.add_argument('--drive', action='store_true', help='publish /cmd_vel (default alone; --fms N drives anyway)')
    p.add_argument('--dry-run', action='store_true', help='never publish, even with --fms N')
    p.add_argument('--fms-start', default='', metavar='CARD',
                   help='started by the orchestrator after FM START (12-17): begin as already started for this card, '
                        'follow from the next FM UPDATE instead of waiting for START ("-" = card unknown)')
    p.add_argument('--distance-mode', choices=['auto', 'camera'], default='auto', help='camera: box height only')
    for k, v in OPTIONS.items():
        p.add_argument('--' + k.replace('_', '-'), type=type(v), default=v)
    p.set_defaults(**PHOTO)
    a = p.parse_args(argv)
    if a.drive and a.dry_run:
        p.error('--drive and --dry-run together')
    # With the FM the program waits for START, so it drives by default (FM START is the go signal).
    a.drive = (a.drive or a.fms > 0) and not a.dry_run
    if a.hybrid_follow == -1:
        a.hybrid_follow = int(bool(a.fms and a.team_nav2 and a.ns))
    if a.hybrid_follow not in (0, 1):
        p.error('--hybrid-follow: -1(자동), 0 또는 1을 사용하세요')
    if a.hybrid_follow and (not a.fms or not a.team_nav2 or not a.ns):
        p.error('혼합 추종에는 --fms, --team-nav2 1, --ns가 필요합니다')
    if a.ns:
        a.scan_topic, a.odom_topic, a.cmd_topic = (a.ns.rstrip('/') + t for t in (a.scan_topic, a.odom_topic, a.cmd_topic))
    if not (0 < a.max_lin <= 0.10 and 0 <= a.max_ang <= 0.5 and 0 < a.search_ang <= 0.5):
        sys.exit('speed cap: max-lin <= 0.10, max-ang <= 0.5')
    if a.pursue_max_lin and not 0 < a.pursue_max_lin < a.max_lin:
        p.error('--pursue-max-lin: 0 (off) or strictly below --max-lin and positive')
    if a.pursue_hold not in (0, 1) or a.yield_wait not in (0, 1):
        p.error('--pursue-hold and --yield-wait: 0 (off) or 1')
    if a.depth_reason and not (5 < a.depth_reason <= 255):
        p.error('--depth-reason: 0 (off) or an agreed uint8 reason outside reserved 0..5')
    if a.team_nav2 not in (0, 1):
        p.error('--team-nav2: 0 (off) or 1')
    if a.no_turn not in (0, 1):
        p.error('--no-turn: 0 (off) or 1')
    if (a.pursue_hold or a.yield_wait or a.depth_reason) and a.fms <= 0:
        p.error('--pursue-hold, --yield-wait and --depth-reason require --fms N')
    return a
