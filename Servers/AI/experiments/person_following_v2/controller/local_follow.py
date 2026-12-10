"""Local-only safety reuse. No serial/network/robot node construction."""
from math import degrees
from controller import Controller
from person_following.robot_control.controller import FollowController, Settings, fresh
from person_following.robot_control.dxl_safety import MotionGuard
from person_following.robot_control.actuation import motor_lease


class LocalFollow:
    def __init__(self, controller_config, settings, safety):
        if settings.get('enable_motion', False):
            raise ValueError('Physical motion is not authorized by this adapter')
        self.observation = Controller(**controller_config)
        self.lidar = FollowController(Settings(**settings), safety)
        self.motor_guard = MotionGuard()  # existing exact watchdog/coast thresholds
        self.selected = None
        self.stopped = True
        self.fault = None
        self.feedback_tick = None

    def select(self, source, epoch, target, generation):
        if not isinstance(source, str) or not source or any(type(v) is not int or v < 0 for v in (epoch,target,generation)):
            raise ValueError('Explicit selection required')
        if self.selected is not None:
            raise ValueError('New selection requires new session instance')
        self.selected = source, epoch, target, generation
        self.stopped = False

    def stop(self):
        self.stopped = True
        self.observation.disconnect()

    def receive(self, item, now_ns):
        identity = tuple(item.get(k) for k in ('source','source_epoch','target_id','lock_generation'))
        if self.stopped or identity != self.selected or item.get('status') != 'valid':
            self.stop()
            return False
        if not self.observation.receive(item, now_ns):
            self.stop()
            return False
        return True

    def scan(self, scan, tick_ns, fault=None):
        self.lidar.receive_scan(scan, tick_ns, fault)

    def feedback(self, tick_ns, rpm, watchdog):
        # Only read-only independently acquired telemetry; no Bus constructed.
        if (type(tick_ns) is not int or tick_ns < 0 or rpm is None or watchdog is None
                or len(rpm) != 2 or len(watchdog) != 2
                or any(not self.observation.number(v) for v in rpm)):
            self.fault = 'invalid_motor_feedback'
            self.stop()
            return
        self.feedback_tick = tick_ns
        reason = self.motor_guard.step(tick_ns/1e9, commanded=False, rpm=rpm, watchdog=watchdog)
        self.fault = self.fault or reason
        if self.fault:
            self.stop()

    def attach_policy(self, policy):
        """policy(packet)->(linear intent, angular intent), no physical estimates."""
        self.policy = policy

    def receive_local(self, item, receive_ns, ingress_ns, *, same_host_verified=False):
        # Only actual same-host monotonic ingress, never capture-clock conversion.
        if (same_host_verified is not True or type(ingress_ns) is not int
                or not fresh(ingress_ns, receive_ns)):
            self.stop()
            return False
        accepted = self.receive(item, receive_ns)
        if accepted:
            self.ingress_ns = ingress_ns
        return accepted

    def proposal(self, now_ns, wall_ns):
        stop = (0.,0.)
        # Re-evaluate local safety each tick even if target has already stopped.
        lidar_fault = self.lidar.lidar_fault(now_ns, wall_ns)
        if (type(now_ns) is not int or type(wall_ns) is not int or self.stopped
                or self.fault or not fresh(self.feedback_tick, now_ns)
                or not fresh(getattr(self,'ingress_ns',None), now_ns)
                or lidar_fault or self.lidar.blocked):
            return stop
        latest = self.observation.latest
        policy = getattr(self,'policy',None)
        if latest is None or policy is None or not fresh(latest[1], now_ns):
            self.stop()
            return stop
        from copy import deepcopy
        try:
            x,z = policy(deepcopy(latest[0]))
        except (ValueError,TypeError,KeyError):
            self.stop()
            return stop
        cfg = self.lidar.settings
        if (not self.observation.number(x) or not self.observation.number(z)
                or x < 0 or x > cfg.max_linear_mps or abs(z) > cfg.max_angular_radps
                or (x != 0 and z != 0)):
            self.stop()
            return stop
        if z != 0 and not self.lidar.rotation_clear:
            return stop
        return x,z
    def output(self, now_ns, wall_ns):
        return self.observation.sink.emit(self.proposal(now_ns, wall_ns))

    @staticmethod
    def existing_motor_lease(stamp_ns, wall_ns, tick_ns, x, z):
        # Reuse exact motor-side command validation for review only, not authority.
        return motor_lease(stamp_ns, wall_ns, tick_ns, x, z, (0.,0.,0.,0.))
