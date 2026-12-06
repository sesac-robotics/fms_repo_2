"""Shadow comparison of the architecture variants on the robot's own inputs. Never drives the motor.

Every robot_node input (follow input, local scan, odometry validity) is also given to three extra
controllers, and their candidates are logged next to the deployed one (A):
  B  AI LiDAR diagnostic: the AI's LiDAR-free intent (vision_following_intent), deployed local coverage
  C  deployed AI intent, occlusion-aware path coverage candidate (controller.path_coverage)
  E  LiDAR-free AI intent and occlusion-aware path coverage
  R  (only with rotation_radius_m) E with rotation candidates enabled: the existing controller rotation rule
     (360-degree 6-degree gap, every return outside the radius), verification of rotation candidates only
  RO as R, but the swept circles must be observed (beam observation up to each return, widest unobserved arc
     <= the 0.03 m body-band limit) instead of the 360-degree gap; the other rotation conditions are unchanged
Authority is simulated per variant with a labelled operator model (start at the first motion candidate, and
again at the next one after each release): A legacy, D pause_hold over A's candidates, E pause_hold over E's,
F transient_pause over E's (short link/camera gaps keep authority at speed 0 for at most 1 s; resume after three
distinct new observations with the same target and the local path clear to 1.1 m).
The shadow controllers are built with enable_motion=False and nothing here reaches a publisher.
"""
from dataclasses import replace

from .controller import Decision, FollowController
from .follow_state import LEGACY, PAUSE_HOLD, TRANSIENT_PAUSE, FollowAuthority

CONTROLLERS = {"B": (True, "angular"), "C": (False, "path"), "E": (True, "path")}
AUTHORITIES = {"A": ("A", LEGACY), "D": ("A", PAUSE_HOLD), "E": ("E", PAUSE_HOLD), "F": ("E", TRANSIENT_PAUSE)}


def vision_observation(observation):
    if observation is None:
        return None
    return dict(observation, following_intent=observation.get("vision_following_intent"),
                decision_reason=observation.get("vision_decision_reason"))


class Shadow:
    def __init__(self, settings, safety, origin_key=None, *, rotation_radius_m=None):
        quiet = replace(settings, enable_motion=False)
        self.controllers = {name: (FollowController(quiet, safety, origin_key, coverage_rule=rule), vision)
                            for name, (vision, rule) in CONTROLLERS.items()}
        if rotation_radius_m is not None:
            rotating = replace(quiet, enable_rotation=True, rotation_clearance_radius_m=rotation_radius_m)
            self.controllers["R"] = (FollowController(rotating, safety, origin_key, coverage_rule="path"), True)
            self.controllers["RO"] = (FollowController(rotating, safety, origin_key, coverage_rule="path",
                                                       rotation_rule="occlusion"), True)
        self.authorities = {name: FollowAuthority(policy) for name, (_, policy) in AUTHORITIES.items()}
        self.starts = dict.fromkeys(AUTHORITIES, 0)
        self.releases = dict.fromkeys(AUTHORITIES, 0)

    def receive_scan(self, scan, tick_ns, fault=None):
        for controller, _ in self.controllers.values():
            controller.receive_scan(scan, tick_ns, fault)

    def receive(self, observation, started_ns, received_ns):
        for controller, vision in self.controllers.values():
            controller.receive(vision_observation(observation) if vision else observation, started_ns, received_ns)

    def step(self, deployed, deployed_controller, tick_ns, wall_ns, odometry_valid, latch):
        """deployed: A's final candidate this tick (after the odometry check). Returns the log record."""
        candidates = {"A": deployed}
        for name, (controller, _) in self.controllers.items():
            proposed = controller.decide(tick_ns, wall_ns)
            if not odometry_valid and proposed.reason not in latch:
                proposed = Decision("odometry_stale_or_invalid")
            candidates[name] = proposed
        data = deployed_controller.observation
        target = (data.get("track_id"), data.get("lock_generation"))
        authority = {}
        for name, (source, _) in AUTHORITIES.items():
            auth, proposed = self.authorities[name], candidates[source]
            controller = deployed_controller if source == "A" else self.controllers[source][0]
            front = controller.front
            if not auth.armed and proposed.reason is None:
                auth.arm(proposed, ready=True, now_s=tick_ns / 1e9, target=target)
                self.starts[name] += 1
            armed = auth.armed
            command = auth.step(proposed, now_s=tick_ns / 1e9, target=target, front_m=front,
                                observation=controller.camera_ns)
            if armed and not auth.armed:
                self.releases[name] += 1
            authority[name] = dict(state=auth.state, armed=auth.armed, held_by=auth.held_by,
                                   reason=auth.disarmed_reason, moving=bool(command.linear_x or command.angular_z),
                                   starts=self.starts[name], releases=self.releases[name])
        path = self.controllers["C"][0].path
        return dict(
            candidates={k: [v.reason, v.linear_x, v.angular_z] for k, v in candidates.items()},
            local_lidar_reason={k: c.scan_fault if not c.coverage or c.scan is None else None
                                for k, (c, _) in self.controllers.items()},
            path=None if path is None else dict(unobserved_m=round(path["max_unobserved_m"], 4),
                                                body_unobserved_m=round(path["body_max_unobserved_m"], 4),
                                                coverage=self.controllers["C"][0].coverage, rule="occlusion",
                                                with_occluded_m=round(path["max_unobserved_with_occluded_m"], 4),
                                                cells=path["cells"]),
            rotation=None if "R" not in self.controllers else dict(
                clear=self.controllers["R"][0].rotation_clear,
                clearance_m=self.controllers["R"][0].rotation_clearance,
                radius_m=self.controllers["R"][0].settings.rotation_clearance_radius_m,
                rotating=self.controllers["R"][0].rotating,
                gap_deg=self.controllers["R"][0].rotation_gap_deg,
                occlusion=dict(clear=self.controllers["RO"][0].rotation_clear,
                               unobserved_m=self.controllers["RO"][0].rotation_unobserved_m,
                               rotating=self.controllers["RO"][0].rotating)),
            authority=authority, simulated_operator=True)
