#!/usr/bin/env python3
"""Photo mode entry point: options -> YOLO, ROS, camera -> every frame: detect -> fsm.step -> /cmd_vel -> record.
  ./run.sh [--drive] [--view 8080] [--fms N] [options]
  alone: dry run unless --drive.  --fms N: drives (FM START is the go signal) unless --dry-run
  --fms N: no camera / YOLO here; the FM AI server's sightings (follow_cmd) drive fsm.step every fms_period s
  standalone mode uses nav_map.launch.py; FM + --team-nav2 uses hybrid direct FOLLOW/SEARCH
  through a collision monitor and team Nav2 for PURSUE.
Pinky bringup has NO cmd_vel timeout; if this is killed hard: ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist {}
"""
import signal
import math
import subprocess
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
    our own command while Nav2 is idle and ZERO_N zeros after it.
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


class FollowFilter:
    """Gate a Collision Monitor response before passing it to the motor topic.

    This does not launch or configure the monitor; callers must also establish
    exclusive command ownership and supply the received message timestamp.
    """
    def __init__(self, timeout=0.3):
        self.timeout = timeout
        self.filtered = None

    def receive(self, lin, ang, now):
        if math.isfinite(lin) and math.isfinite(ang):
            self.filtered = (lin, ang, now)
        else:
            self.filtered = None

    def command(self, requested, now, nav_pending):
        if nav_pending:
            return None  # Team Nav2 exclusively owns the motor command.
        if not self.filtered or not 0 <= now - self.filtered[2] <= self.timeout:
            return (0., 0.)
        desired_v, desired_w = requested
        if not (math.isfinite(desired_v) and math.isfinite(desired_w)):
            return (0., 0.)
        v, w, _ = self.filtered
        # A previous filtered command must never restart a stopped request or
        # reverse the direction of a newly requested pivot.
        if desired_v <= 0. or v < 0.:
            v = 0.
        else:
            v = min(v, desired_v)
        if not desired_w or w * desired_w <= 0.:
            w = 0.
        else:
            w = math.copysign(min(abs(w), abs(desired_w)), desired_w)
        return v, w


class CollisionMonitor:
    """Start the Nav2 collision filter used only by direct follow commands."""
    def __init__(self, node, namespace, msg_type):
        from lifecycle_msgs.srv import ChangeState
        from lifecycle_msgs.msg import Transition
        from ament_index_python.packages import get_package_prefix, get_package_share_directory, PackageNotFoundError
        self.node, self.filter = node, FollowFilter()
        self.process = None
        base = namespace.rstrip('/')
        self.request = node.create_publisher(msg_type, base + '/follow_velocity_request', 10)
        node.create_subscription(msg_type, base + '/follow_velocity_filtered', self.on_filtered, 10)
        self.client = node.create_client(ChangeState, base + '/follow_collision_monitor/change_state')
        for name, ns in node.get_node_names_and_namespaces():
            if name == 'follow_collision_monitor' and ns.rstrip('/') == base:
                raise RuntimeError('추종 충돌 감시 노드가 이미 실행 중입니다')
        try:
            params = Path(get_package_share_directory('farmmate_mission')) / 'config' / 'nav2_follow.yaml'
        except PackageNotFoundError:  # 소스만 있는 격리 모의시험
            params = Path(__file__).resolve().parent / 'nav2_follow.yaml'
        if not params.is_file():
            raise RuntimeError(f'추종 설정 파일이 없습니다: {params}. farmmate_mission을 다시 빌드하세요')
        executable = str(Path(get_package_prefix('nav2_collision_monitor')) / 'lib' / 'nav2_collision_monitor' / 'collision_monitor')
        self.process = subprocess.Popen([executable,
            '--ros-args', '-r', '__node:=follow_collision_monitor', '-r', '__ns:=' + base,
            '-r', '/tf:=tf', '-r', '/tf_static:=tf_static', '--params-file', str(params)])
        try:
            if not self.client.wait_for_service(timeout_sec=10.):
                raise RuntimeError('추종 충돌 감시 노드에 연결할 수 없습니다')
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = transition
                future = self.client.call_async(req)
                finished = threading.Event()
                future.add_done_callback(lambda _: finished.set())
                if not finished.wait(8.) or future.exception() or not future.result().success:
                    raise RuntimeError('추종 충돌 감시 노드를 활성화하지 못했습니다')
        except BaseException:
            self.close()
            raise

    def on_filtered(self, msg):
        self.filter.receive(msg.linear.x, msg.angular.z, time.monotonic())

    def close(self):
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()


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
    nav = Nav(node, a.drive, a.ns if a.team_nav2 else '', wait_terminal=bool(a.hybrid_follow))
    gate = TeamGate() if a.team_nav2 else None
    fsm = FSM(a, Sensors(node, a), nav)
    link = None
    if a.fms:
        from fms_link import FmsLink
        link = FmsLink(node, a.fms, fsm)
    if not gate:   # own Nav2: output remapped to /cmd_vel_nav_out; fsm.guard passes it on (sole /cmd_vel publisher)
        def on_nav_cmd(m):
            fsm.nav_cmd[:] = [time.monotonic(), m.linear.x, m.angular.z]
        node.create_subscription(Twist, '/cmd_vel_nav_out', on_nav_cmd, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    if a.drive and not (nav.client.wait_for_server(timeout_sec=10.) and (a.hybrid_follow or a.no_turn or nav.spin_client.wait_for_server(timeout_sec=5.))):
        rclpy.try_shutdown()
        sys.exit('Nav2 not available: ' + (f'team Nav2 under {a.ns or "/"} (start_mate)' if gate else
                 'photo mode drives with Nav2, start nav_map.launch.py first'))

    monitor = CollisionMonitor(node, a.ns, Twist) if a.drive and a.hybrid_follow else None

    def send(lin, ang):
        if a.drive and (gate is None or gate(lin, ang, nav.driving())):
            t = Twist()
            t.linear.x, t.angular.z = float(lin), float(ang)
            # 12-17 user trial: SEARCH turns skip the collision monitor (BasketSweepYaw stopped every search turn).
            # The user keeps the area clear. Remove 'and fsm.state != SEARCH' to put SEARCH back under the monitor.
            # if monitor is not None:   # before 12-17
            if monitor is not None and fsm.state != 'SEARCH':
                if monitor.process.poll() is not None:
                    pub.publish(Twist())
                    raise RuntimeError('추종 충돌 감시 노드가 예기치 않게 종료됐습니다')
                monitor.request.publish(t)
                filtered = monitor.filter.command((lin, ang), time.monotonic(), nav.driving())
                if filtered is None:
                    return
                t.linear.x, t.angular.z = filtered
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
                if (a.hybrid_follow and not hold and not o and link.lost
                        and fsm.state in ('WAIT', 'FOLLOW')
                        and t0 - link.update_t >= a.frame_timeout):
                    # A stale single LOST must not start a new pursuit. An active
                    # Nav2 goal is not canceled here: link.hold owns the longer
                    # FM disconnection timeout and cancels it if updates stop.
                    hold = 'fms: waiting for fresh LOST'
                elif (a.hybrid_follow and not hold and not o and not link.lost
                      and fsm.state == 'FOLLOW' and t0 - fsm.last_seen_t >= a.frame_timeout):
                    hold = 'fms: waiting for observation'
                dets, t0 = ([{'bbox_xyxy': box_from(o[0], o[1], a)}], o[2]) if o else ([], t0)
            else:
                frame, hold = cam.capture_array(), None
                dets = [d for d in model.detect(frame, confidence=a.conf_track if fsm.state == 'FOLLOW' else a.conf_lock)
                        if (d['bbox_xyxy'][2] - d['bbox_xyxy'][0]) * 640 <= a.max_aspect * (d['bbox_xyxy'][3] - d['bbox_xyxy'][1]) * 480]
            now = time.monotonic()
            was_search = fsm.state == 'SEARCH'
            lin, ang, reason, seen = (0., 0., hold, None) if hold else fsm.step(frame, dets, now, t0)
            if a.hybrid_follow and was_search and seen is not None:
                lin, ang, fsm.hold = 0., 0., None
                reason = 'search reacquired: stop before follow'
            send(lin, ang)
            if link:
                link.send(reason)
            rec.frame(now, t0, frame, dets, fsm, lin, ang, reason, seen)
            if link:
                time.sleep(max(0., a.fms_period - (time.monotonic() - now)))
    finally:
        nav.cancel()
        time.sleep(0.2)
        stop_all()          # zero first, then close the record
        if monitor is not None:
            monitor.close()
        rec.close()
        if cam:
            cam.stop()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        print('stopped (zero sent)' if a.drive else 'dry run done', flush=True)


if __name__ == '__main__':
    main()
