#!/usr/bin/env python3
"""Entry point: options -> YOLO, ROS, camera -> every frame: detect -> fsm.step -> /cmd_vel -> record.
  ./run.sh person|photo [--drive] [--view 8080] [--fms N] [options]
  alone: dry run unless --drive.  --fms N: drives (FM START is the go signal) unless --dry-run
  --fms N: no camera / YOLO here; the FM AI server's sightings (follow_cmd) drive fsm.step every fms_period s
  photo: start nav_map.launch.py first (saved map + AMCL + Nav2); every move goes through Nav2
  photo --team-nav2 1: goals go to the team Nav2 under --ns; we publish only our own close-range turn (TeamGate)
Pinky bringup has NO cmd_vel timeout; if this is killed hard: ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist {}
"""
import signal
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import config  # noqa: E402
from fsm import FSM  # noqa: E402
from nav import Nav  # noqa: E402
from recorder import Recorder  # noqa: E402
from sensors import Sensors  # noqa: E402
from vision import box_from  # noqa: E402

ZERO_N = 5      # zeros after our own turn ends (same count as stop_all)


class TeamGate:
    """--team-nav2: the team Nav2 publishes cmd_vel itself (FM call moves, and our photo goals). We publish only
    our own command (the in-place turn toward a close card, Nav2 idle) and ZERO_N zeros after it.
    Nothing before START, while Nav2 drives, or after STOP: never fight the team Nav2."""
    def __init__(self):
        self.zeros = 0

    def __call__(self, lin, ang, nav_driving):
        if nav_driving:
            self.zeros = 0
            return False
        if lin or ang:
            self.zeros = ZERO_N
            return True
        if self.zeros:
            self.zeros -= 1
            return True
        return False


def main(argv=None):
    a = config.parse(argv)
    model = cam = None
    if not a.fms:
        from ncnn_adapter import DirectNCNN
        model = DirectNCNN(Path(a.model_dir) / 'model.ncnn.param', Path(a.model_dir) / 'model.ncnn.bin',
                           'in0', 'out0', verified_raw=True, threads=2)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import Twist
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C is handled here: zero first
    node = rclpy.create_node('pf_chase')
    pub = node.create_publisher(Twist, a.cmd_topic, 10)
    nav = Nav(node, a.drive, a.ns if a.team_nav2 else '') if a.mode == 'photo' else None
    gate = TeamGate() if a.team_nav2 else None
    fsm = FSM(a, Sensors(node, a), nav)
    link = None
    if a.fms:
        from fms_link import FmsLink
        link = FmsLink(node, a.fms, fsm)
    if nav and not gate:   # own Nav2: output remapped to /cmd_vel_nav_out; fsm.guard passes it on (sole /cmd_vel publisher)
        def on_nav_cmd(m):
            fsm.nav_cmd[:] = [time.monotonic(), m.linear.x, m.angular.z]
        node.create_subscription(Twist, '/cmd_vel_nav_out', on_nav_cmd, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    if nav and a.drive and not (nav.client.wait_for_server(timeout_sec=10.) and nav.spin_client.wait_for_server(timeout_sec=5.)):
        rclpy.try_shutdown()
        sys.exit('Nav2 not available: ' + (f'team Nav2 under {a.ns or "/"} (start_mate)' if gate else
                 'photo mode drives with Nav2, start nav_map.launch.py first'))

    def send(lin, ang):
        if a.drive and (gate is None or gate(lin, ang, nav.driving())):
            t = Twist()
            t.linear.x, t.angular.z = float(lin), float(ang)
            pub.publish(t)

    def stop_all(*_):
        """Zeros on exit. --team-nav2: only if our own turn was running (Nav2 stops itself on cancel; an FM call
        move driven by the team Nav2 must not get our zeros)."""
        if gate is not None and not gate.zeros:
            return
        for _ in range(ZERO_N):
            if a.drive:
                pub.publish(Twist())
            time.sleep(0.02)

    signal.signal(signal.SIGTERM, lambda *_: (stop_all(), sys.exit(0)))
    if not a.fms:
        from picamera2 import Picamera2
        from libcamera import Transform
        cam = Picamera2()
        cam.configure(cam.create_video_configuration(main={'size': (640, 480), 'format': 'RGB888'},
                                                     transform=Transform(hflip=1, vflip=1), queue=False))  # upside down
        cam.start()
    start = time.monotonic()
    rec = Recorder(a, start)
    print(f'{"DRIVE" if a.drive else "DRY RUN (no publish)"}  max_lin={a.max_lin}', flush=True)
    try:
        while a.seconds <= 0 or time.monotonic() - start < a.seconds:
            t0 = time.monotonic()
            if link:        # server sighting (once, when a new one came) as the box our camera would have given
                frame, hold = None, link.hold(t0)
                o = None if hold else link.take()
                dets, t0 = ([{'bbox_xyxy': box_from(o[0], o[1], a)}], o[2]) if o else ([], t0)
            else:
                frame, hold = cam.capture_array(), None
                dets = [d for d in model.detect(frame, confidence=a.conf_track if fsm.state == 'FOLLOW' else a.conf_lock)
                        if (d['bbox_xyxy'][2] - d['bbox_xyxy'][0]) * 640 <= a.max_aspect * (d['bbox_xyxy'][3] - d['bbox_xyxy'][1]) * 480]
            now = time.monotonic()
            lin, ang, reason, seen = (0., 0., hold, None) if hold else fsm.step(frame, dets, now, t0)
            send(lin, ang)
            if link:
                link.send(reason)
            rec.frame(now, t0, frame, dets, fsm, lin, ang, reason, seen)
            if link:
                time.sleep(max(0., a.fms_period - (time.monotonic() - now)))
    finally:
        if nav:
            nav.cancel()
            time.sleep(0.2)
        stop_all()          # zero first, then close the record
        rec.close()
        if cam:
            cam.stop()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        print('stopped (zero sent)' if a.drive else 'dry run done', flush=True)


if __name__ == '__main__':
    main()
