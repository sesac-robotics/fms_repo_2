"""Summarize the simulated motor authorities (A, D, E, F) of a dry-run Shadow log. Nothing is replayed: the
authority states are the ones robot_node computed live from its own inputs.

Per authority:
  armed_share       time with authority / log time
  moving_share      time with a nonzero command (speed candidate > 0) / log time; also / armed time
  pause_s, hold_s   time in PAUSE (link/camera gap) and HOLD (bearing pause)
  starts, releases  simulated operator starts and releases by reason
  pause episodes    count, duration p50 / max, how each ended (FOLLOW resume, HOLD, release reason)
  longest_armed_s
Windows (--window NAME=FROM:TO seconds from the log start) give the same per window plus the state sequence, for
the injected link gaps, target change and obstacle steps.

python -B shadow_authority_report.py LOG.jsonl [--window gap3=120:126 ...] [--out OUT.json]
"""
import argparse, collections, json
from pathlib import Path


def load(path):
    rows = []
    for line in open(path):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if (r.get("shadow") or {}).get("authority"):
            rows.append(r)
    return rows


def quant(values, p):
    v = sorted(values)
    return round(v[min(len(v) - 1, int(p * len(v)))], 3) if v else None


def summarize(rows, name, t0):
    total = armed = moving = 0.
    by_state = collections.Counter()
    releases = collections.Counter()
    pauses, pause_start, pause_end = [], None, collections.Counter()
    streak, longest = None, 0.
    sequence = []
    for i, r in enumerate(rows):
        a = r["shadow"]["authority"][name]
        t = (r["timestamp_ns"] - t0) / 1e9
        dt = (rows[i + 1]["timestamp_ns"] - r["timestamp_ns"]) / 1e9 if i + 1 < len(rows) else 0.
        dt = min(dt, 0.5)                               # a logging gap is not counted as a state
        total += dt
        armed += dt if a["armed"] else 0.
        moving += dt if a["moving"] else 0.
        by_state[a["state"]] += dt
        if not sequence or sequence[-1][1] != a["state"]:
            sequence.append((round(t, 2), a["state"], a["reason"] if not a["armed"] else a["held_by"]))
        prev = rows[i - 1]["shadow"]["authority"][name] if i else None
        if prev is not None and prev["armed"] and not a["armed"]:
            releases[a["reason"]] += 1
        if a["armed"]:
            streak = t if streak is None else streak
            longest = max(longest, t - streak)
        else:
            streak = None
        if a["state"] == "PAUSE" and pause_start is None:
            pause_start = t
        elif a["state"] != "PAUSE" and pause_start is not None:
            pauses.append(t - pause_start)
            pause_end["release:" + str(a["reason"]) if not a["armed"] else a["state"]] += 1
            pause_start = None
    return dict(seconds=round(total, 1), armed_share=round(armed / total, 3) if total else None,
                moving_share=round(moving / total, 3) if total else None,
                moving_share_of_armed=round(moving / armed, 3) if armed else None,
                moving_s=round(moving, 1), pause_s=round(by_state["PAUSE"], 1), hold_s=round(by_state["HOLD"], 1),
                states_s={k: round(v, 1) for k, v in by_state.most_common()},
                starts=rows[-1]["shadow"]["authority"][name]["starts"] - rows[0]["shadow"]["authority"][name]["starts"]
                + (1 if rows[0]["shadow"]["authority"][name]["armed"] else 0),
                releases=dict(releases.most_common()), pause_episodes=len(pauses),
                pause_s_p50=quant(pauses, .5), pause_s_max=round(max(pauses, default=0.), 3),
                pause_ended=dict(pause_end), longest_armed_s=round(longest, 2), sequence=sequence)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("log")
    p.add_argument("--window", action="append", default=[])
    p.add_argument("--out")
    a = p.parse_args()
    rows = load(a.log)
    t0 = rows[0]["timestamp_ns"]
    names = list(rows[0]["shadow"]["authority"])
    candidate_moving = sum(r["shadow"]["candidates"]["E"][1] > 0 for r in rows) / len(rows)
    result = dict(log=Path(a.log).name, records=len(rows), e_candidate_moving_share_of_records=round(candidate_moving, 3),
                  authorities={n: {k: v for k, v in summarize(rows, n, t0).items() if k != "sequence"} for n in names},
                  windows={})
    for spec in a.window:
        label, span = spec.split("=")
        lo, hi = map(float, span.split(":"))
        part = [r for r in rows if lo <= (r["timestamp_ns"] - t0) / 1e9 < hi]
        if part:
            result["windows"][label] = {n: summarize(part, n, t0) for n in names}
    text = json.dumps(result, indent=1)
    if a.out:
        Path(a.out).write_text(text)
    print(text)


if __name__ == "__main__":
    main()
