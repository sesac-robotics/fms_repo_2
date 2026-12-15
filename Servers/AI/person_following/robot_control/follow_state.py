"""Motor authority state for the follow controller. Pure logic: no ROS, no motor.

States
  FOLLOW       armed, the controller proposes motion and it is passed on
  HOLD         armed, speed 0 for a normal pause; authority is kept (only with a policy that allows it)
  PAUSE        armed, speed 0 after a short link/camera gap (transient_pause policy only)
  REACQUIRING  not armed, the target is lost and the AI is looking for it
  FAULT        not armed, a supply/link/watchdog condition is failing
  DISARMED     not armed, nothing failing; motion needs a new operator start

The controller's decision is the only source of motion: every state other than FOLLOW sends speed 0 in the
same tick. A disarm is never undone here; only arm() (an operator start consumed by robot_node) grants
authority again. LEGACY reproduces robot_node before this module: any stop reason releases authority.
"""
from dataclasses import dataclass

from .controller import Decision

# Supply, link and watchdog failures (STOP and release; shown as FAULT while they last).
FAULTS = frozenset({
    "communication_unavailable", "command_timeout", "unexpected_source", "session_not_running",
    "camera_stale_or_invalid", "odometry_stale_or_invalid", "local_scan_unavailable", "local_scan_stale",
    "local_scan_invalid", "local_tf_unavailable", "log_unavailable", "motor_path_not_exclusive",
    "camera_unavailable", "stale_lidar", "lidar_unavailable", "base_transform_unavailable",
    "session_paused_or_waiting",
})
TARGET_LOSS = frozenset({"target_lost"})
# Normal pauses: the target is tracked and every input is valid, the bearing (or, later, the distance)
# only says "do not move now". Candidate: keep authority (HOLD) instead of releasing it.
PAUSES = frozenset({"hold", "rotation_disabled", "distance_hold"})
# Short supply/link gaps (a late or failed poll, an expired camera frame). With the transient_pause policy speed is
# 0 in the same tick and authority is kept for at most max_transient_pause_s. Motion resumes only after
# transient_resume_observations consecutive motion decisions on distinct new observations (the caller's observation
# identity, the signed camera capture time), each with the same known target and the local path clear to the
# resume distance. The same evidence on bearing-pause decisions (hold, rotation_disabled: valid data, the target only
# off-axis) ends the transient pause and leaves an ordinary pause_hold HOLD, counted from the start of the gap.
# An unknown target during a link gap is never taken as evidence of the same target. Every other
# fault, a target loss or change, an obstacle, a local sensor failure, a longer gap and an operator stop release.
# The expiry limits themselves (command lease, camera and scan age) are unchanged.
TRANSIENT_FAULTS = frozenset({"communication_unavailable", "command_timeout", "camera_stale_or_invalid"})
# Path not clear or not observed: speed 0 immediately. Releasing authority stays the default; resuming
# without an operator is a separate candidate that is never enabled on the robot.
OBSTACLES = frozenset({
    "local_obstacle_detected", "local_forward_hysteresis", "local_path_unobserved",
    "rotation_clearance_unavailable", "obstacle_in_forward_path", "forward_hysteresis",
    "insufficient_lidar_coverage",
})


@dataclass(frozen=True)
class Policy:
    name: str = "legacy"
    pause_keeps_authority: bool = False
    max_pause_s: float = 10.0               # candidate value: a pause longer than this releases authority
    obstacle_auto_resume: bool = False      # candidate only (Mock); not applied to the robot
    resume_valid_ticks: int = 10            # consecutive motion decisions before an obstacle hold resumes
    resume_front_m: float = 1.1             # the controller's resume distance
    lease_s: float = 30.0                   # authority older than this cannot auto-resume
    transient_pause: bool = False           # keep authority at speed 0 through short link/camera gaps
    max_transient_pause_s: float = 1.0      # a transient gap longer than this releases authority
    transient_resume_observations: int = 3  # distinct new valid observations before a transient pause resumes

    def __post_init__(self):
        if not (self.max_pause_s > 0 and self.resume_valid_ticks >= 1 and self.resume_front_m > 0
                and self.lease_s > 0 and self.max_transient_pause_s > 0 and self.transient_resume_observations >= 1):
            raise ValueError("Invalid follow authority policy")


LEGACY = Policy()
PAUSE_HOLD = Policy(name="pause_hold", pause_keeps_authority=True)


def transient_pause_candidate(max_pause_s=1.0, resume_observations=3):
    return Policy(name=f"transient_pause_{max_pause_s:g}s", pause_keeps_authority=True, transient_pause=True,
                  max_transient_pause_s=max_pause_s, transient_resume_observations=resume_observations)


# pause_hold + transient link/camera pause (1 s, 3 distinct observations). Selectable, never the default.
TRANSIENT_PAUSE = Policy(name="transient_pause", pause_keeps_authority=True, transient_pause=True,
                         max_transient_pause_s=1.0, transient_resume_observations=3)
POLICIES = {"legacy": LEGACY, "pause_hold": PAUSE_HOLD, "transient_pause": TRANSIENT_PAUSE}


class FollowAuthority:
    def __init__(self, policy=LEGACY):
        self.policy = policy
        self.armed = False
        self.state = "DISARMED"
        self.disarmed_reason = "control_released"
        self.held_by = None
        self.held_since = None
        self.valid_ticks = 0
        self.armed_at = None
        self.target = None
        self.transient_since = None     # first transient fault of the current pause (transient_pause only)
        self.last_observation = None    # identity of the last observation counted toward a transient resume

    def release(self, reason):
        """Operator stop, shutdown or any other external release."""
        self._disarm(reason)

    def arm(self, proposed, *, ready, now_s, target):
        """Operator start (already validated and consumed once by robot_node). True when granted."""
        if ready and proposed.reason is None:
            self.armed, self.state, self.disarmed_reason = True, "FOLLOW", None
            self.held_by = self.held_since = self.transient_since = None
            self.valid_ticks, self.armed_at, self.target = 0, now_s, target
            return True
        self._disarm(proposed.reason or "arm_preconditions_failed")
        return False

    def step(self, proposed, *, now_s, target, fault=None, front_m=None, observation=None):
        """Return the decision for the motor this tick. fault is a robot-side failure outside the controller
        (log, motor path); it matters only while armed. observation identifies the input behind this decision
        (signed camera capture time); without it a transient pause cannot resume."""
        if not self.armed:
            self.state = self._idle_state(proposed.reason)
            return Decision(self.disarmed_reason)
        reason = fault or proposed.reason
        policy = self.policy
        pause = reason in PAUSES and policy.pause_keeps_authority
        obstacle = reason in OBSTACLES and policy.obstacle_auto_resume
        transient = reason in TRANSIENT_FAULTS and policy.transient_pause
        if (obstacle or self.held_by in OBSTACLES) and now_s - self.armed_at > policy.lease_s:
            return self._disarm("authorization_lease_expired")
        if reason is not None and not (pause or obstacle or transient):
            return self._disarm(reason)
        # A failed poll clears the observation, so the target is unknown (None, None) during a link gap; that is
        # not a change. A known other target releases at once, and a resume needs the same target again.
        unknown = transient and target is not None and all(v is None for v in target)
        if target != self.target and not unknown:
            return self._disarm("target_lock_mismatch")
        if reason is not None:
            # An obstacle hold keeps its stricter resume conditions even if a pause reason follows it.
            if pause and self.transient_since is not None:
                if self._recovered(front_m, observation):     # link back, data valid: an ordinary bearing pause
                    self.transient_since = self.last_observation = None
                    self.valid_ticks = 0
            else:
                self.valid_ticks, self.last_observation = 0, None
            if transient and self.transient_since is None:
                self.transient_since = now_s
            return self._hold(self.held_by if self.held_by in OBSTACLES else reason, now_s)
        if self.held_by in OBSTACLES:
            self.valid_ticks += 1
            if not (self.valid_ticks >= policy.resume_valid_ticks
                    and front_m is not None and front_m >= policy.resume_front_m):
                return self._hold(self.held_by, now_s)
        if self.transient_since is not None and not self._recovered(front_m, observation):
            return self._hold(self.held_by, now_s)
        self.state, self.held_by, self.held_since, self.valid_ticks = "FOLLOW", None, None, 0
        self.transient_since = self.last_observation = None
        return proposed

    def _recovered(self, front_m, observation):
        """Count a distinct new observation with the path clear to the resume distance (the target was checked by
        the caller); a decision without a clear path restarts the count. True once enough were seen."""
        if front_m is None or front_m < self.policy.resume_front_m:
            self.valid_ticks = 0
        elif observation is not None and observation != self.last_observation:
            self.valid_ticks += 1
            self.last_observation = observation
        return self.valid_ticks >= self.policy.transient_resume_observations

    def _hold(self, reason, now_s):
        if self.held_since is None:
            self.held_since = now_s
        self.held_by = reason
        if reason in PAUSES and now_s - self.held_since > self.policy.max_pause_s:
            return self._disarm("pause_timeout")
        if self.transient_since is not None and now_s - self.transient_since > self.policy.max_transient_pause_s:
            return self._disarm("transient_timeout")
        self.state = "PAUSE" if self.transient_since is not None else "HOLD"
        return Decision(reason)

    def _disarm(self, reason):
        self.transient_since = self.last_observation = None
        self.armed = False
        self.disarmed_reason = reason
        self.held_by = self.held_since = None
        self.valid_ticks = 0
        self.state = self._idle_state(reason)
        return Decision(reason)

    @staticmethod
    def _idle_state(reason):
        return "FAULT" if reason in FAULTS else "REACQUIRING" if reason in TARGET_LOSS else "DISARMED"
