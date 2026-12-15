"""Audit human event timing and score recovery without assuming unsampled identities."""
from collections import Counter
from dataclasses import dataclass
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"target_tracking"))
from analysis import is_right

VISIBLE = {"present","present_missed"}
BUDGETS = (.5,1.,2.,3.)
MODELS = ("baseline","osnet_x0_25","osnet_x0_5","osnet_x1_0","osnet_ain_x1_0",
          "fastreid_bot_r50_ibn","solider_swin_tiny")


@dataclass(frozen=True)
class Episode:
    scenario: str
    recorded_start: int
    recorded_end: int
    earliest: int
    latest: int
    safe_end: int
    next_absent: int | None
    absence: int


def audit(video, labels, events):
    """Use reviewed absence/presence bounds; event windows identify episodes only."""
    episode, issues = [], []
    scenario = video.split("/")[1]
    ordered = sorted(labels)
    for row in sorted(events,key=lambda e:int(e["start"])):
        left,right = int(row["start"]),int(row["end"])
        if row["event"]=="loss":
            contradictions = [f for f in ordered if left<=f<=right and labels[f]["status"] in VISIBLE]
            if contradictions:
                issues.append(dict(scenario=scenario,kind="loss_presence_conflict",start=left,end=right,
                                   frames=" ".join(map(str,contradictions)),
                                   detail="Reviewed presence overrides the Loss interval."))
        if row["event"]!="reappearance":
            continue
        positive = next((f for f in ordered if left<=f<=right and labels[f]["status"] in VISIBLE),None)
        if positive is None:
            issues.append(dict(scenario=scenario,kind="missing_present_in_event",start=left,end=right,frames="",
                               detail="No manually confirmed presence in the reappearance anchor window."))
            continue
        absent = max((f for f in ordered if f<positive and labels[f]["status"]=="absent"),default=None)
        if absent is None:
            issues.append(dict(scenario=scenario,kind="missing_preceding_absence",start=left,end=right,frames="",
                               detail="No manually confirmed absence before reappearance."))
            continue
        if left<=absent:
            issues.append(dict(scenario=scenario,kind="reappearance_window_contains_absence",start=left,end=right,
                               frames=str(absent),detail="The stored start is not an exact reappearance timestamp."))
        following = next((f for f in ordered if f>positive and labels[f]["status"]=="absent"),None)
        safe_end = max(f for f in ordered if f>=positive and (following is None or f<following)
                       and labels[f]["status"] in VISIBLE)
        episode.append(Episode(scenario,left,right,absent+1,positive,safe_end,following,absent))
    return episode,issues


def verdict(row, label):
    if not label or not row["target_bbox"] or label["status"] in {"present_missed","uncertain"}:
        return None
    if label["status"]=="absent":
        return False
    return is_right(row,label)


def recovery_transitions(rows, labels):
    """Report exact labels separately from uninterrupted, later same-track confirmation."""
    transitions = []
    n = len(rows)
    for i,row in enumerate(rows):
        if row["event"]!="recovered":
            continue
        track = row["target_track_id"]
        exact = verdict(row,labels.get(i))
        first_check, proof, evidence, end = None,None,"unverified",i
        negatives = None
        for f in range(i,n):
            current = rows[f]
            if f!=i and (not track or current["state"]!="TRACKING" or not current["target_bbox"] or
                         current["target_track_id"]!=track or current["event"]=="recovered"):
                break
            end = f
            result = verdict(current,labels.get(f))
            if result is not None and first_check is None:
                first_check = f
                if result:
                    proof,evidence = f,"exact_verified" if f==i else "continuity_verified"
                else:
                    negatives,evidence = f,"exact_false" if f==i else "continuity_conflict"
        transitions.append(dict(recovered_frame=i,track_id=track,segment_end=end,confirmation_frame=proof,
                                contradictory_frame=negatives,exact_status="unverified" if exact is None
                                else "verified_correct" if exact else "verified_false",evidence=evidence))
    return transitions


def outcome(episode, fps, transitions, duration):
    steps = math.floor(duration*fps+1e-9)
    guaranteed = min(episode.earliest+steps,episode.safe_end)
    possible = min(episode.latest+steps,episode.safe_end)
    candidates = [r for r in transitions if episode.earliest<=r["recovered_frame"]<=possible]
    clean = [r for r in candidates if r["confirmation_frame"] is not None and
             episode.latest<=r["confirmation_frame"]<=episode.safe_end]
    exact = [r for r in clean if r["recovered_frame"]<=guaranteed]
    uncertain = [r for r in candidates if r["evidence"]=="unverified" or
                 (r["confirmation_frame"] is not None and r not in clean)]
    false = [r for r in candidates if r["evidence"]=="exact_false"]
    continuity_conflict = [r for r in candidates if r["evidence"]=="continuity_conflict"]
    # When observed visibility runs out before a deadline, do not count the
    # unobserved interval as a definite failure.
    censored = episode.safe_end<episode.latest+steps and (
        episode.next_absent is None or episode.next_absent>episode.safe_end+1)
    if exact:
        label,chosen = "verified_within_budget",exact[0]
    elif clean:
        label,chosen = "verified_timing_uncertain",clean[0]
    elif uncertain:
        label,chosen = "unverified",uncertain[0]
    elif false or continuity_conflict:
        label,chosen = ("verified_false" if false else "continuity_conflict"),(false or continuity_conflict)[0]
    elif censored:
        label,chosen = "visibility_censored",{}
    else:
        label,chosen = "no_recovered_output",{}
    fired,checked = chosen.get("recovered_frame"),chosen.get("confirmation_frame")
    def bound(frame,start):
        return round(max(0,frame-start)/fps,5) if frame is not None else None
    return dict(scenario=episode.scenario,event_start=episode.recorded_start,event_end=episode.recorded_end,
                reappearance_earliest=episode.earliest,reappearance_latest=episode.latest,
                last_confirmed_present=episode.safe_end,next_confirmed_absence=episode.next_absent,
                allowance_s=duration,deadline_guaranteed=guaranteed,deadline_possible=possible,
                recovered_frame=fired,confirmation_frame=checked,exact_frame_evidence=chosen.get("exact_status"),
                verification_basis=chosen.get("evidence"),status=label,
                recovery_lower_s=bound(fired,episode.latest),recovery_upper_s=bound(fired,episode.earliest),
                confirmation_lower_s=bound(checked,episode.latest),confirmation_upper_s=bound(checked,episode.earliest),
                candidate_transitions=len(candidates),unverified_candidates=len(uncertain),visibility_censored=censored)


def totals(rows, labels, transitions):
    count = Counter()
    for f,label in labels.items():
        status = label["status"]
        if status=="uncertain":
            count["uncertain"]+=1
            continue
        output = bool(rows[f]["target_bbox"])
        correct = is_right(rows[f],label)
        count["evaluable"]+=1
        count["present"]+=status in VISIBLE
        count["correct"]+=correct
        count["wrong"]+=output and not correct
        count["miss"]+=not output and status in VISIBLE
        count["absent"]+=status=="absent"
        count["absent_output"]+=status=="absent" and output
    count["outputs"] = sum(bool(r["target_bbox"]) for r in rows if r["state"]!="UNINITIALIZED")
    count["post_init_frames"] = sum(r["state"]!="UNINITIALIZED" for r in rows)
    count["aliases"] = sum(bool(r["target_bbox"]) and r.get("rival_higher",False) for r in rows)
    count["aliases_reviewed"] = sum(bool(rows[f]["target_bbox"]) and rows[f].get("rival_higher",False)
                                   for f,g in labels.items() if g["status"] in {"present","absent"})
    count["aliases_wrong"] = sum(bool(rows[f]["target_bbox"]) and rows[f].get("rival_higher",False)
                                and not is_right(rows[f],g) for f,g in labels.items()
                                if g["status"] in {"present","absent"})
    count["transitions"] = len(transitions)
    count["exact_unverified"] = sum(r["exact_status"]=="unverified" for r in transitions)
    count["false_recovery"] = sum(r["evidence"]=="exact_false" for r in transitions)
    count["continuity_conflict"] = sum(r["evidence"]=="continuity_conflict" for r in transitions)
    count["unverified"] = sum(r["evidence"]=="unverified" for r in transitions)
    count["verified_transitions"] = sum(r["evidence"] in {"exact_verified","continuity_verified"} for r in transitions)
    count["lost_frames"] = sum(r["state"] in {"LOST","RECOVERY_CANDIDATE"} for r in rows)
    return count
