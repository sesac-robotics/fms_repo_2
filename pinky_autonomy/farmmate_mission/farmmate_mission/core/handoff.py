"""Offline decision prototype. All distances in cm, time in seconds. No ROS output."""
from dataclasses import dataclass
from math import isfinite

@dataclass(frozen=True)
class Evidence:
    request: int
    response: int | None
    stop_at: float
    received_at: float | None
    mode: str
    odom_at: float | None
    still_since: float | None
    rear_margin_cm: float | None
    route_checked: bool
    nav_idle: bool

def valid(*xs):
    return all(x is not None and isfinite(x) for x in xs)

def judge(e: Evidence, now: float) -> str:
    """Only a candidate for re-planning. Caller must keep stopped for any HOLD."""
    if not valid(now, e.stop_at) or now < e.stop_at:
        return 'HOLD_CLOCK'
    if not e.nav_idle:
        return 'HOLD_NAV'
    if e.response != e.request or e.response is None:
        return 'HOLD_REQUEST'
    if (e.mode != 'PAUSED' or not valid(e.received_at)
        or not e.stop_at < e.received_at <= now or now-e.received_at > .5):
        return 'HOLD_ACK'
    if (not valid(e.odom_at, e.still_since)
        or not e.stop_at <= e.still_since <= e.odom_at <= now
        or now-e.odom_at > .2 or e.odom_at-e.still_since < .25):
        return 'HOLD_MOTION'
    if not valid(e.rear_margin_cm) or e.rear_margin_cm < 5:
        return 'HOLD_REAR'
    if not e.route_checked:
        return 'HOLD_ROUTE'
    return 'REPLAN_CANDIDATE'

class Clearance:
    """Track the furthest observed in-aisle point in a straight odometry frame."""
    def __init__(self):
        self.origin=None
        self.far=None
        self.seen_side=False
        self.margin=None
        self.updated=None

    def observe(self, pose, heading, width, points, now):
        from math import sin,cos
        self.margin=None
        if not valid(*pose,heading,width,now) or width<=0:
            return
        x,y,yaw=pose
        if self.origin is None:
            self.origin=x,y,yaw-heading
        x0,y0,axis=self.origin
        along=(x-x0)*cos(axis)+(y-y0)*sin(axis)
        if cos(yaw-axis-heading)<.98:
            return
        for dx,lat in points:
            if not valid(dx,lat) or abs(lat)>width/2-.025 or not -.28<dx<.5:
                continue
            self.far=max(self.far if self.far is not None else -1e6,along+dx)
            if -.18<dx<=.03:
                self.seen_side=True
        self.updated=now
        if self.seen_side and self.far is not None:
            rear=.177*cos(yaw-axis)+.056*abs(sin(yaw-axis))
            self.margin=100*(along-rear-self.far)

class Standstill:
    """Reject gaps, motion, stale odometry and samples predating cancellation."""
    def __init__(self):
        self.last=self.since=None

    def update(self,t,v,w):
        if not valid(t,v,w) or abs(v)>.005 or abs(w)>.05:
            self.since=self.last=None
            return
        if self.last is None or not 0<t-self.last<=.2:
            self.since=t
        self.last=t

    def times(self,after):
        return self.last, (max(after,self.since) if self.since is not None else None)

    def ready(self,after,now):
        last,since=self.times(after)
        return valid(last,since,now) and 0<=now-last<=.2 and last-since>=.25

class Channel:
    """Single-host monotonic request numbers. A stopped request cannot restart."""
    def __init__(self):
        self.token=0
        self.stamp=-1
        self.active=False

    def accept(self,request,stamp,go,now):
        if (type(request)!=int or request<=0 or type(go)!=bool or
            type(stamp) not in (int,float) or not valid(stamp,now) or
            not 0<=now-stamp<=.5 or stamp<=self.stamp or request<self.token):
            return False
        if go and request==self.token and not self.active:
            return False
        if go and request!=self.token and self.active:
            return False
        self.token,self.stamp,self.active=request,stamp,go
        return True

class Exchange:
    """Access from the operator using its existing lock, monotonic seconds."""
    def __init__(self):
        self.token=0
        self.sample=None
        self.motion=Standstill()
        self.locked=False

    def begin(self,now):
        self.token=max(self.token+1,int(now*1e9))
        self.sample=None
        self.locked=True
        return self.token

    def receive(self,message,now):
        import json
        try:
            token,t,text,margin=json.loads(message)
            if (type(token)!=int or token!=self.token or type(t) not in (int,float)
                or not valid(t,now) or not 0<=now-t<=.5 or type(text)!=str
                or not text.split() or (self.sample and t<=self.sample[0])):
                return
            if margin is not None and (type(margin) not in (int,float) or not valid(margin)):
                return
            self.sample=(t,text,margin)
        except (ValueError,TypeError,OverflowError):
            return

    def evidence(self,stop_at,idle,route):
        t,text,margin=self.sample or (None,'UNKNOWN',None)
        last,since=self.motion.times(stop_at)
        return Evidence(self.token,self.token if self.sample else None,stop_at,t,text.split()[0],
                        last,since,margin,route,idle)
