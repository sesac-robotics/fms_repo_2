"""Offline replay of a robot_node dry-run log under the architecture variants. Nothing feeds a controller.

A  logged: AI LiDAR gate + local 6-degree coverage + legacy authority (as deployed)
B  AI LiDAR diagnostic: a record stopped only by an AI LiDAR reason gets the bearing rule instead. Exact: the
   controller checks every local condition before the upstream intent, so such a record passed them all.
C  path-aware local coverage: local coverage is re-decided per scan with the candidate (raw scans matched by
   header stamp); records whose scan has no raw match are counted as unmatched and keep the logged decision.
   The AI LiDAR gate stays (its own 6-degree rule is not re-decided: C changes the robot only).
D  pause_hold authority over A's candidates.
E  B + C + D.
Authority is replayed with FollowAuthority and an operator model: one start at the first eligible record and,
for the re-authorization count, a new start at the next eligible record after each release.

python -B architecture_replay.py ROBOT.jsonl OUT.json [--raw DIR ...] [--from S] [--to S] [--max-unobserved-m 0.10]
       [--assume-candidate-pass]
--assume-candidate-pass is an ESTIMATE for logs without raw scans: every fresh scan is taken to pass the
candidate (justify it with raw scans of the same position and environment; the output is labelled).
"""
import argparse, collections, glob, json
from pathlib import Path

import numpy as np

from person_following.robot_control.controller import Decision
from person_following.robot_control.follow_state import FAULTS, LEGACY, OBSTACLES, PAUSE_HOLD, PAUSES, FollowAuthority
from person_following.sensor_fusion.path_safety import path_geometry, path_observation
from person_following.sensor_fusion.scan import Scan
from person_following.settings import PACKAGE, read_yaml

SAFETY = read_yaml(PACKAGE / "control.yaml")["spatial"]["vision_safety"]
# The robot checks link, lock, session, camera, target and bearing before the upstream intent, mirroring the
# AI order (camera, visibility, bearing, LiDAR), so an upstream STOP reaching that check is an AI LiDAR stop.
AI_LIDAR = {"stale_lidar", "lidar_unavailable", "insufficient_lidar_coverage", "obstacle_in_forward_path",
            "forward_hysteresis", "base_transform_unavailable", "upstream_lidar_stop"}
PRE_LOCAL = {"communication_unavailable", "command_timeout", "unexpected_source", "target_unlocked",
             "target_lock_mismatch", "session_not_running", "camera_stale_or_invalid", "target_lost",
             "odometry_stale_or_invalid"}
LOCAL_COVERAGE = {"local_lidar_invalid", "local_path_unobserved", "local_scan_invalid"}
LOCAL_BLOCK = {"local_obstacle_or_hysteresis", "local_obstacle_detected", "local_forward_hysteresis"}
# Older logs name the merged reasons; map them onto the authority classes.
LEGACY_NAMES = {"local_lidar_invalid": "local_path_unobserved", "local_obstacle_or_hysteresis": "local_obstacle_detected"}
STOP_M, RESUME_M = SAFETY["forward_stop_distance_m"], SAFETY["forward_resume_distance_m"]


def bearing_rule(bearing):
    if bearing is None:
        return "bearing_invalid"
    return (None if abs(bearing) <= SAFETY["bearing_deadband_deg"] else
            "hold" if abs(bearing) < SAFETY["rotate_threshold_deg"] else "rotation_disabled")


class AssumedPass(dict):
    """Estimate only: every scan passes the candidate coverage."""
    def __contains__(self, key):
        return key is not None

    def __getitem__(self, key):
        return (None, True)


def raw_coverage(dirs, limit):
    """header stamp -> (old 6-degree coverage, candidate coverage) for every recorded scan."""
    out = {}
    for d in dirs:
        for f in sorted(glob.glob(str(Path(d) / "scans-*.npz"))):
            z = np.load(f)
            for i in range(len(z["stamp_ns"])):
                base = z["base_from_scan"][i]
                if not np.isfinite(base).all():
                    out[int(z["stamp_ns"][i])] = (False, False)
                    continue
                scan = Scan(int(z["stamp_ns"][i]), "rplidar_link", float(z["angle_min"][i]),
                            float(z["angle_increment"][i]), float(z["range_min"][i]), float(z["range_max"][i]),
                            float(z["scan_time"][i]), float(z["time_increment"][i]),
                            tuple(z["ranges"][i].astype(float)), 0, 0., base_from_scan=base)
                _, old, _, (_, _, _, _, supply, _) = path_geometry(scan, SAFETY)
                obs = path_observation(scan, SAFETY["corridor_half_width_m"], RESUME_M)
                out[int(z["stamp_ns"][i])] = (bool(old), bool(supply and obs["max_unobserved_m"] <= limit))
    return out


def variant_reasons(rows, *, decouple, coverage):
    """Candidate stop reason per record (None = motion candidate)."""
    blocked, last_stamp, reasons, unmatched = True, None, [], 0
    for r in rows:
        reason = r["candidate"]["reason"]
        stamp = r.get("local_scan_stamp_ns")
        front = (r.get("local_lidar_clearance_m") or {}).get("front")
        if coverage is not None and reason not in PRE_LOCAL:
            fresh = stamp is not None and 0 <= r["timestamp_ns"] - stamp < 300_000_000
            if stamp is not None and stamp in coverage:
                covered = coverage[stamp][1]
            else:
                covered = bool(r.get("local_lidar_coverage_valid"))
                unmatched += 1
            if stamp != last_stamp:
                last_stamp = stamp
                if not (fresh and covered) or (front is not None and front <= STOP_M):
                    blocked = True
                elif front is None or front >= RESUME_M:
                    blocked = False
            if not (fresh and covered):
                blocked = True
                reason = "local_path_unobserved" if fresh else "local_scan_stale"
            elif blocked:
                reason = "local_obstacle_detected" if front is not None and front <= STOP_M else "local_forward_hysteresis"
            elif reason in LOCAL_COVERAGE | LOCAL_BLOCK:
                # Locally clear now: continue with the controller's remaining checks as logged.
                reason = ("bearing_invalid" if r.get("bearing_deg") is None else
                          "upstream_lidar_stop" if r.get("intent") == "STOP" else bearing_rule(r.get("bearing_deg")))
        if decouple and reason in AI_LIDAR and r.get("intent") == "STOP":
            reason = bearing_rule(r.get("bearing_deg"))
        reasons.append(reason)
    return reasons, unmatched


def follow_stats(rows, reasons):
    t = [(r["timestamp_ns"] - rows[0]["timestamp_ns"]) / 1e9 for r in rows]
    follow = [x is None for x in reasons]
    best, start, trans = 0., None, 0
    for i, f in enumerate(follow):
        if f and (i == 0 or not follow[i - 1]):
            start = t[i]
        if f:
            best = max(best, t[i] - start)
        if i and f != follow[i - 1]:
            trans += 1
    kinds = collections.Counter(
        "follow" if x is None else "pause" if x in PAUSES else "ai_lidar" if x in AI_LIDAR else
        "local_coverage" if x in {"local_path_unobserved", "local_lidar_invalid"} else
        "obstacle" if x in OBSTACLES | LOCAL_BLOCK else "fault" if x in FAULTS else "target" if x and "target" in x
        else "other" for x in reasons)
    n = len(rows)
    return dict(follow_ratio=round(sum(follow) / n, 4), longest_follow_s=round(best, 2), transitions=trans,
                share={k: round(v / n, 4) for k, v in kinds.most_common()},
                reasons={k: round(v / n, 4) for k, v in collections.Counter(reasons).most_common(10)})


def authority(rows, reasons, policy):
    """Operator model: start at the first eligible record; after a release, a new start at the next eligible one."""
    auth = FollowAuthority(policy)
    armed_time = moving = 0.
    releases = collections.Counter()
    unauthorized = 0
    first_release_s = None
    authorized_since_release = True
    for i, (r, reason) in enumerate(zip(rows, reasons)):
        now = r["timestamp_ns"] / 1e9
        dt = (rows[i + 1]["timestamp_ns"] - r["timestamp_ns"]) / 1e9 if i + 1 < len(rows) else 0.
        target = (r.get("target_id"), r.get("lock_generation"))
        proposed = Decision(LEGACY_NAMES.get(reason, reason), linear_x=0.05 if reason is None else 0.)
        if not auth.armed and proposed.reason is None:
            auth.arm(proposed, ready=True, now_s=now, target=target)
            authorized_since_release = True
        was_armed = auth.armed
        command = auth.step(proposed, now_s=now, target=target, front_m=(r.get("local_lidar_clearance_m") or {}).get("front"))
        if was_armed and not auth.armed:
            releases[auth.disarmed_reason] += 1
            authorized_since_release = False
            if first_release_s is None:
                first_release_s = (r["timestamp_ns"] - rows[0]["timestamp_ns"]) / 1e9
        if command.linear_x or command.angular_z:
            moving += dt
            if not authorized_since_release:
                unauthorized += 1
        armed_time += dt if auth.armed else 0.
    total = (rows[-1]["timestamp_ns"] - rows[0]["timestamp_ns"]) / 1e9
    pause_releases = sum(v for k, v in releases.items() if k in PAUSES or k == "pause_timeout")
    safety_releases = sum(v for k, v in releases.items() if k not in PAUSES and k != "pause_timeout")
    return dict(policy=policy.name, armed_ratio=round(armed_time / total, 4), moving_ratio=round(moving / total, 4),
                releases=sum(releases.values()), releases_per_min=round(sum(releases.values()) / total * 60, 1),
                unnecessary_releases_on_pause=pause_releases, safety_releases=safety_releases,
                release_reasons=dict(releases.most_common(8)), first_release_s=first_release_s,
                unauthorized_motion_records=unauthorized)


def link_stats(rows):
    polls = {}
    for r in rows:
        h = r.get("http")
        if h:
            polls[h["request_started_monotonic_ns"]] = h
    ok = sorted((h for h in polls.values() if h.get("error") is None and h.get("status") == 200),
                key=lambda h: h["request_started_monotonic_ns"])
    ends = [h["request_finished_monotonic_ns"] for h in ok]
    gaps = sorted((b - a) / 1e6 for a, b in zip(ends, ends[1:]))
    lat = sorted(h["elapsed_ms"] for h in ok)
    q = lambda v, p: round(v[min(len(v) - 1, int(p * len(v)))], 1) if v else None
    return dict(polls=len(polls), poll_ok=len(ok), api_latency_ms_p50_p95_p99=[q(lat, p) for p in (.5, .95, .99)],
                observation_gap_ms_p50_p99_max=[q(gaps, p) for p in (.5, .99, 1.)],
                gaps_over_300ms=sum(g > 300 for g in gaps))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("robot"); p.add_argument("out")
    p.add_argument("--raw", nargs="*", default=[]); p.add_argument("--from", dest="a", type=float, default=0.)
    p.add_argument("--to", dest="b", type=float, default=1e9)
    p.add_argument("--max-unobserved-m", type=float, default=0.10)
    p.add_argument("--assume-candidate-pass", action="store_true")
    a = p.parse_args()
    rows = [json.loads(line) for line in open(a.robot) if line.strip()]
    t0 = rows[0]["timestamp_ns"]
    rows = [r for r in rows if a.a <= (r["timestamp_ns"] - t0) / 1e9 < a.b]
    coverage = (AssumedPass() if a.assume_candidate_pass else
                raw_coverage(a.raw, a.max_unobserved_m) if a.raw else None)
    result = dict(records=len(rows), seconds=round((rows[-1]["timestamp_ns"] - rows[0]["timestamp_ns"]) / 1e9, 1),
                  link=link_stats(rows), variants={})
    plans = dict(A=(False, None, LEGACY), B=(True, None, LEGACY), D=(False, None, PAUSE_HOLD))
    if coverage is not None:
        plans.update(C=(False, coverage, LEGACY), E=(True, coverage, PAUSE_HOLD))
        if isinstance(coverage, AssumedPass):
            result["coverage_source"] = "ESTIMATE: candidate assumed to pass every fresh scan"
        else:
            matched = sum(1 for r in rows if r.get("local_scan_stamp_ns") in coverage)
            result["coverage_source"] = "raw scans matched by header stamp"
            result["raw_scan_match"] = dict(records_with_matched_scan=matched, ratio=round(matched / len(rows), 4),
                                            raw_scans=len(coverage),
                                            old_pass=round(np.mean([v[0] for v in coverage.values()]), 4),
                                            candidate_pass=round(np.mean([v[1] for v in coverage.values()]), 4))
    for name, (decouple, cov, policy) in plans.items():
        reasons, unmatched = variant_reasons(rows, decouple=decouple, coverage=cov)
        result["variants"][name] = dict(follow_stats(rows, reasons), authority=authority(rows, reasons, policy),
                                        unmatched_scan_records=unmatched if cov is not None else None)
    Path(a.out).write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
