"""Strict 025 to FollowPath handoff for the upgraded operator."""
import math
from handoff import judge
import path_plan as pp

def can_start(seg,io,now):
    if not io.stationary(seg.block_t,now) or seg.av_obs is None or seg.av_s0 is None:
        return False
    # Budget for 12 cm of obstacle depth plus 6 cm for latency. Actual exit
    # still requires a measured rear margin. Do not count beyond the first bend.
    end=seg.av_cum[-1]
    ref=seg.av_ref
    initial=seg._ref_at(io.pose()[:2])[2]
    for i,(_,_,h) in enumerate(ref):
        if seg.av_cum[i]>=seg.av_s0 and abs(pp.wrap(h-initial))>.25:
            end=seg.av_cum[i]
            break
    seg.av_limit=end
    return end-seg.av_obs>=.12+seg.p['avoid_rear']+.05+.06

def check_exit(seg,io,now):
    v=seg.avoid_seg
    state=io.evidence(v.t0,False)
    pose=io.pose()
    if not pose:
        return 'FAIL','위치 없음'
    s,lat,h=seg._ref_at(pose[:2])
    if s>=seg.av_limit-.06 or s-seg.av_s0>=seg.p['avoid_max_m']:
        return 'FAIL','복귀 여유 부족'
    fresh=(state.response==seg.token and state.received_at is not None and
           0<=now-state.received_at<=.5 and state.mode=='DRIVING')
    if not fresh or v.state!='GO':
        seg.av_go_t=None
        return None
    if seg.av_go_t is None:
        seg.av_go_t=state.received_at
    if (state.received_at-seg.av_go_t<seg.p['avoid_go_hold'] or
        state.rear_margin_cm is None or not state.rear_margin_cm>=5):
        return None
    yaw=abs(math.degrees(pp.wrap(pose[2]-h)))
    if abs(lat)<=seg.p['avoid_back_lat'] and yaw<=seg.p['avoid_back_deg']:
        seg.av_side=None
    elif seg.p['avoid_side_ok'] and yaw<=seg.p['avoid_side_deg']:
        seg.av_side=lat
    else:
        return None
    return 'DONE','GO와 차체 뒤 여유 확인'

def route_clear(seg,io):
    pose=io.pose()
    if not pose or not seg.fit:
        return False
    s,lat,h=seg._ref_at(pose[:2])
    if s>=seg.av_limit-.02 or abs(pp.wrap(pose[2]-h))>math.radians(seg.p['avoid_back_deg']):
        return False
    if abs(lat)>seg.p['avoid_back_lat']:
        if not seg.p['avoid_side_ok'] or abs(pp.wrap(pose[2]-h))>math.radians(seg.p['avoid_side_deg']):
            return False
        seg.av_side=lat
        merged=pp.side_merge(seg.av_ref,pose,lat,seg.p['avoid_rear'],seg.p['avoid_merge_swing'])
        if not merged:
            return False
        points=merged[0]
    else:
        seg.av_side=None
        points=pp.plan([pose[:2]]+[q for q in seg._nodes_left() if seg._ref_at(q)[0]>s+.005],seg.fit,True)[0]
    return len(points)>1 and seg.fit.fits(*pose) and seg.fit.fits_path(points)

def tick(seg,io,now):
    v=seg.avoid_seg
    if v.phase!='stopping':
        v.tick(io,now)
        if v.phase!='stopping':
            result=check_exit(seg,io,now)
            if result:
                v._finish(io,now,*result)
        elif v.result=='DONE':
            v.result='FAIL'  # do not accept an unsolicited DONE
        return 'RUNNING'
    io.vision_enable(False)
    io.cmd(0.,0.)
    info=io.evidence(v.stop_t,route_clear(seg,io) if v.result=='DONE' else False)
    verdict=judge(info,now)
    if info.request==seg.token and verdict=='REPLAN_CANDIDATE':
        io.exchange.locked=False
        seg.after_avoid=True
        return seg._resume(io,now,v.note)
    if now-v.stop_t>v.p['stop_wait']:
        seg.note=f'HOLD_HANDOFF {verdict} {v.note}'
        return 'FAIL'
    return 'RUNNING'
