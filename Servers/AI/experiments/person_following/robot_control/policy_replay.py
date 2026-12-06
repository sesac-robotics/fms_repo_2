"""Offline replay of motor-authority policies over recorded robot_node decisions. Nothing feeds a controller.

Candidate streams come from the dry-run Shadow record of each tick (decided live on the robot's own inputs):
  A  deployed controller (AI LiDAR gate, 6-degree local coverage)
  E  LiDAR-free AI intent (vision_following_intent) + occlusion-aware local path coverage (Shadow E)
Policies (follow_state.FollowAuthority, unchanged code paths):
  legacy                 any stop reason releases authority (deployed)
  pause_hold             bearing pauses keep authority up to 10 s
  transient_pause[_<w>s] pause_hold + short link/camera gaps (TRANSIENT_FAULTS) keep authority at speed 0 for at most
                         w seconds (robot_node: transient_pause = 1 s, N = 3); resume needs N consecutive motion
                         decisions on distinct new observations, the same target and front >= 1.1 m
Observation identity: the camera capture time, timestamp_ns - capture_to_decision_ms (both from the robot's wall
clock; identical for every tick decided on the same frame). None when the record has no camera age.
Operator model (labelled): one start at the first motion candidate and again at the next one after each release;
the number of starts is the number of operator re-authorizations the policy would need.

Independent checks (not using the authority code):
  wrong_auto_resume   a resume without a start where, since the pause began, a non-pausing reason occurred, the target
                      changed, the transient window was exceeded, or the local path was not clear (transient resume:
                      front >= 1.1 m; bearing-pause resume: front > 1.0 m as in continuous deployed motion), or,
                      after a link/camera gap, fewer than N distinct observations with a motion or bearing-pause
                      decision and a clear path in the unbroken run before the resume. N such observations within the
                      window end the gap (link recovered); a later resume is then judged as a bearing-pause resume
  hazard_motion       motion in a tick whose stream reason is an obstacle/unobserved path/local sensor/target reason or
                      whose logged front clearance is <= 1.0 m
  link/camera gaps    every release that happens inside a transient run begun while armed, with its delay from the
                      run start (legacy: immediate; transient pause: at the window, or earlier for another reason)

python -B policy_replay.py OUT.json LOG.jsonl [LOG.jsonl ...] [--from S --to S]
"""
import argparse, collections, json
from dataclasses import replace
from pathlib import Path

from person_following.robot_control.controller import Decision
from person_following.robot_control.follow_state import (LEGACY, OBSTACLES, PAUSE_HOLD, PAUSES, TRANSIENT_FAULTS,
                                                         TRANSIENT_PAUSE, FollowAuthority, transient_pause_candidate)
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
STOP_M, RESUME_M = SAFETY["forward_stop_distance_m"], SAFETY["forward_resume_distance_m"]
AI_LIDAR = {"stale_lidar", "lidar_unavailable", "insufficient_lidar_coverage", "obstacle_in_forward_path",
            "forward_hysteresis", "base_transform_unavailable"}
TARGET = {"target_lost", "target_unlocked", "target_lock_mismatch"}
LOCAL_SENSOR = {"local_scan_unavailable", "local_scan_stale", "local_scan_invalid", "local_tf_unavailable",
                "odometry_stale_or_invalid"}
HAZARD = OBSTACLES | {"local_obstacle_or_hysteresis", "local_lidar_invalid"} | LOCAL_SENSOR | TARGET
POLICIES = [LEGACY, PAUSE_HOLD, transient_pause_candidate(0.5, 3), TRANSIENT_PAUSE, transient_pause_candidate(2.0, 3),
            replace(transient_pause_candidate(1.0, 1), name="transient_pause_1s_1obs"),
            replace(transient_pause_candidate(1.0, 10), name="transient_pause_1s_10obs")]


def kind(reason):
    if reason is None:
        return "follow"
    if reason in TRANSIENT_FAULTS:
        return "transient_link_camera"
    if reason in AI_LIDAR:
        return "ai_lidar"
    if reason in PAUSES or reason == "pause_timeout":
        return "pause"
    if reason == "transient_timeout":
        return "long_gap"
    if reason in TARGET:
        return "target"
    if reason in OBSTACLES or reason in LOCAL_SENSOR or reason.startswith("local_"):
        return "local_safety"
    return "other"


def load(paths, a, b):
    rows = []
    for path in paths:
        t0 = None
        for line in open(path):
            try:
                r = json.loads(line)
            except ValueError:
                continue
            t0 = t0 or r["timestamp_ns"]
            if not a <= (r["timestamp_ns"] - t0) / 1e9 < b:
                continue
            c = (r.get("shadow") or {}).get("candidates") or {}
            c2d = r.get("capture_to_decision_ms")
            obs = round((r["timestamp_ns"] - c2d * 1e6) / 1e5) if type(c2d) in (int, float) else None
            rows.append(dict(t=r["timestamp_ns"] / 1e9, target=(r.get("target_id"), r.get("lock_generation")), obs=obs,
                             front=(r.get("local_lidar_clearance_m") or {}).get("front"),
                             A=(c.get("A") or [r["candidate"]["reason"]])[0], E=(c.get("E") or [None, None])[0]
                             if c else None, has_e=bool(c.get("E")), file=Path(path).name))
    return rows


def episodes(rows, stream, members):
    """Consecutive runs of the stream reason in members: (start index, end index, duration s)."""
    out, start = [], None
    for i, r in enumerate(rows):
        if r[stream] in members:
            start = i if start is None else start
        elif start is not None:
            out.append((start, i - 1, rows[i]["t"] - rows[start]["t"]))
            start = None
    return out


def quant(values, ps=(.5, .9, .99)):
    v = sorted(values)
    return [round(v[min(len(v) - 1, int(p * len(v)))], 3) for p in ps] if v else None


def replay(rows, stream, policy):
    auth = FollowAuthority(policy)
    starts = 0
    streaks, streak_start = [], None
    moving_s = armed_s = 0.
    disarms, stops, disarm_reasons = collections.Counter(), collections.Counter(), collections.Counter()
    resumes = collections.Counter()
    wrong, wrong_examples, hazard_motion = 0, [], 0
    pause_start = arm_target = None
    pause_reasons = set()
    was_moving = False
    window = policy.max_transient_pause_s if policy.transient_pause else 0.
    first_transient = None
    gap_start, long_gap = None, []        # transient run that began while armed; releases caused by it
    clear_obs = set()                     # distinct observations with a motion decision and a clear path, unbroken
    for i, r in enumerate(rows):
        reason = r[stream]
        now = r["t"]
        dt = rows[i + 1]["t"] - now if i + 1 < len(rows) and rows[i + 1]["file"] == r["file"] else 0.
        if i and rows[i - 1]["file"] != r["file"] and auth.armed:      # never carry authority across logs
            auth.release("log_boundary")
        proposed = Decision(reason, linear_x=0.05 if reason is None else 0.)
        if not auth.armed and reason is None:
            if auth.arm(proposed, ready=True, now_s=now, target=r["target"]):
                starts += 1
                streak_start, arm_target = now, r["target"]
                pause_start, pause_reasons, first_transient = None, set(), None
        armed_before, state_before = auth.armed, auth.state
        if reason in TRANSIENT_FAULTS:
            gap_start = now if gap_start is None and armed_before else gap_start
        else:
            gap_start = None
        if ((reason is None or reason in PAUSES) and r["front"] is not None and r["front"] >= RESUME_M
                and r["obs"] is not None):
            clear_obs.add(r["obs"])
        else:
            clear_obs = set()
        command = auth.step(proposed, now_s=now, target=r["target"], front_m=r["front"], observation=r["obs"])
        moving = bool(command.linear_x)
        if armed_before and not auth.armed:
            disarms[kind(auth.disarmed_reason)] += 1
            disarm_reasons[auth.disarmed_reason] += 1
            if gap_start is not None:
                long_gap.append(dict(t=round(gap_start, 2), release_after_s=round(now - gap_start, 3),
                                     reason=auth.disarmed_reason))
            streaks.append(now - streak_start)
        if auth.armed and not moving:
            if pause_start is None:
                pause_start, pause_reasons = now, set()
            pause_reasons.add(reason)
            if reason in TRANSIENT_FAULTS and first_transient is None:
                first_transient = now
        if (reason in PAUSES and first_transient is not None and len(clear_obs) >= policy.transient_resume_observations
                and now - first_transient <= window + 0.11):
            first_transient = None              # link recovered inside the window: an ordinary bearing pause now
            resumes["transient_recovered_to_pause"] += 1
        if moving and armed_before and state_before in ("HOLD", "PAUSE"):
            resumes["after_transient" if first_transient is not None else "after_pause"] += 1
            bad = []
            if any(x is not None and x not in TRANSIENT_FAULTS | PAUSES for x in pause_reasons):
                bad.append("non_pausing_reason_during_pause")
            if r["target"] != arm_target:
                bad.append("target_changed")
            if first_transient is not None and now - first_transient > window + 0.11:
                bad.append("window_exceeded")
            # A transient resume must see the path clear to the resume distance (policy); a bearing pause resumes
            # like the deployed controller's continuous motion, which needs only front > stop distance.
            need = RESUME_M if first_transient is not None else STOP_M
            if r["front"] is None or r["front"] < need or (need == STOP_M and r["front"] <= STOP_M):
                bad.append("path_not_clear")
            if first_transient is not None and len(clear_obs) < policy.transient_resume_observations:
                bad.append("insufficient_new_observations")
            if bad:
                wrong += 1
                if len(wrong_examples) < 5:
                    wrong_examples.append(dict(t=round(now, 2), problems=bad, front=r["front"],
                                               pause_reasons=sorted(map(str, pause_reasons))))
        if moving:
            pause_start, pause_reasons, first_transient = None, set(), None
        if moving and (reason in HAZARD or (r["front"] is not None and r["front"] <= STOP_M)):
            hazard_motion += 1
        if was_moving and not moving:
            stops[kind(auth.disarmed_reason if not auth.armed else reason)] += 1
        was_moving = moving
        moving_s += dt if moving else 0.
        armed_s += dt if auth.armed else 0.
    if auth.armed and streak_start is not None:
        streaks.append(rows[-1]["t"] - streak_start)
    necessary = disarms["target"] + disarms["local_safety"] + disarms["long_gap"]
    return dict(policy=policy.name, operator_starts=starts, armed_s=round(armed_s, 1), moving_s=round(moving_s, 1),
                longest_armed_s=round(max(streaks, default=0.), 2), armed_streak_s_p50_p90=quant(streaks, (.5, .9)),
                disarms=dict(disarms), disarm_reasons=dict(disarm_reasons.most_common(10)), unnecessary_disarms=disarms["transient_link_camera"] + disarms["ai_lidar"],
                necessary_disarms=necessary, stops=dict(stops), auto_resumes=dict(resumes),
                wrong_auto_resume=wrong, wrong_examples=wrong_examples, hazard_motion_ticks=hazard_motion,
                releases_during_link_camera_gaps=long_gap[:20],
                gap_release_after_s_max_by_reason={k: max(g["release_after_s"] for g in long_gap if g["reason"] == k)
                                                   for k in sorted({g["reason"] for g in long_gap})})


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out"); p.add_argument("logs", nargs="+")
    p.add_argument("--from", dest="a", type=float, default=0.); p.add_argument("--to", dest="b", type=float, default=1e9)
    a = p.parse_args()
    rows = load(a.logs, a.a, a.b)
    streams = ["A"] + (["E"] if all(r["has_e"] for r in rows) else [])
    total = sum(rows[i + 1]["t"] - rows[i]["t"] for i in range(len(rows) - 1) if rows[i + 1]["file"] == rows[i]["file"])
    result = dict(logs=[Path(x).name for x in a.logs], records=len(rows), seconds=round(total, 1), streams={})
    for s in streams:
        eps = episodes(rows, s, TRANSIENT_FAULTS)
        d = [x[2] for x in eps]
        result["streams"][s] = dict(
            reasons={k: v for k, v in collections.Counter(kind(r[s]) for r in rows).most_common()},
            transient_episodes=dict(count=len(d), duration_s_p50_p90_p99=quant(d),
                                    max_s=round(max(d, default=0.), 2),
                                    share_le_0_3s=round(sum(x <= .3 for x in d) / max(1, len(d)), 3),
                                    share_le_1s=round(sum(x <= 1. for x in d) / max(1, len(d)), 3),
                                    share_le_2s=round(sum(x <= 2. for x in d) / max(1, len(d)), 3)),
            policies=[replay(rows, s, pol) for pol in POLICIES],
)
    Path(a.out).write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
