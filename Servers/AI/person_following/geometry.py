"""Camera-relative geometry and an interchangeable distance estimator."""
from dataclasses import dataclass
from hashlib import sha256
import math

import cv2
import numpy as np


def center(box):
    x,y,r,b=box
    return (x+r)/2,(y+b)/2


def camera_group(metadata):
    source=metadata.get("source")
    resolution=metadata.get("resolution",{})
    size=[resolution.get("width"),resolution.get("height")]
    if not source or not all(isinstance(value,int) and value>0 for value in size):
        return None
    return dict(source_fingerprint=sha256(source.encode()).hexdigest(),size=size)


def box_features(box,shape,confidence,gates):
    x,y,r,b=box
    height,width=shape[:2]
    bh,bw=b-y,r-x
    lo,hi=gates["shape_ratio"]
    if (confidence<gates["min_confidence"] or min(x,y,width-r,height-b)<gates["edge_px"] or
            bh<gates["min_height_px"] or not lo<=bw/bh<=hi):
        return None
    return dict(height=bh/height,width=bw/width,area=math.sqrt(bh*bw/(height*width)))


class Camera:
    """Intrinsic matrix in camera optical convention, x right, y down, z forward."""
    def __init__(self, calibration=None):
        self.calibration=calibration
        if calibration:
            if (len(calibration["size"])!=2 or min(calibration["size"])<=0 or
                    not all(math.isfinite(calibration[k]) for k in ("fx","fy","cx","cy")) or
                    min(calibration["fx"],calibration["fy"])<=0):
                raise ValueError("Invalid calibrated intrinsics")

    def ray(self,x,y,shape):
        c=self.calibration
        if c is None or list(shape[:2][::-1])!=c["size"]:
            return None
        K=np.asarray([[c["fx"],0,c["cx"]],[0,c["fy"],c["cy"]],[0,0,1]],dtype=float)
        distortion=np.asarray(c.get("distortion",[]),dtype=float)
        point = np.array([[[x,y]]],dtype=float)
        if c.get("distortion_model") == "equidistant":
            u,v = cv2.fisheye.undistortPoints(point, K, distortion)[0,0]
        else:
            u,v = cv2.undistortPoints(point,K,distortion if distortion.size else None)[0,0]
        return np.array([u,v,1.])

    def project(self, optical):
        c = self.calibration
        K = np.array([[c["fx"],0,c["cx"]],[0,c["fy"],c["cy"]],[0,0,1]], dtype=float)
        distortion = np.asarray(c.get("distortion", []), dtype=float)
        zero = np.zeros(3)
        if c.get("distortion_model") == "equidistant":
            pixels, _ = cv2.fisheye.projectPoints(optical.reshape(1,-1,3), zero, zero, K, distortion)
        else:
            pixels, _ = cv2.projectPoints(optical, zero, zero, K, distortion if distortion.size else None)
        return pixels.reshape(-1,2)

    def position(self,box,shape):
        x,y=center(box)
        height,width=shape[:2]
        ray=self.ray(x,y,shape)
        error=(x-width/2)/(width/2)
        return dict(bbox=list(box),center_x=x,center_y=y,normalized_center_error=error,
                    bearing_deg=math.degrees(math.atan(ray[0])) if ray is not None else None,
                    image_region="LEFT" if error<-.15 else "RIGHT" if error>.15 else "CENTER")


@dataclass(frozen=True)
class Distance:
    value: float | None = None
    method: str | None = None
    reason: str | None = None


class DistanceEstimator:
    def __init__(self,gates,camera,profile=None,depth_provider=None):
        self.gates,self.camera,self.profile,self.depth_provider=gates,camera,profile,depth_provider

    def estimate(self,box,shape,confidence):
        if self.depth_provider:
            depth=self.depth_provider(box,shape)
            if depth is not None and math.isfinite(depth) and depth>0:
                return Distance(float(depth),"external_depth")
        features=box_features(box,shape,confidence,self.gates)
        if features is None:
            return Distance(reason="low_confidence_clipped_or_implausible_box")
        plane=(self.camera.calibration or {}).get("ground_plane")
        if plane:
            ray=self.camera.ray((box[0]+box[2])/2,box[3],shape)
            if ray is not None:
                normal=np.asarray(plane["normal"],dtype=float)
                length=np.linalg.norm(normal)
                offset=float(plane["offset_m"])
                if normal.shape==(3,) and length>0 and math.isfinite(offset):
                    n=normal/length
                    denom=float(np.dot(n,ray))
                    if abs(denom)>1e-9 and -offset/length/denom>0:
                        point=ray*(-offset/length/denom)
                        depth=float(np.linalg.norm(point-n*np.dot(n,point)))
                        if math.isfinite(depth) and depth>0:
                            return Distance(depth,"ground_plane")
        if self.profile is None or list(shape[:2][::-1])!=self.profile["size"]:
            return Distance(reason="missing_matching_calibration")
        value=predict(self.profile,features[self.profile["method"]],self.gates["support_tolerance"])
        if value is None:
            return Distance(reason="outside_calibration_support")
        return Distance(value,"bbox_"+self.profile["method"]+"_exploratory")


def predict(profile,feature,tolerance):
    lower,upper=profile["support"]
    if not lower*(1-tolerance)<=feature<=upper*(1+tolerance):
        return None
    value=math.exp(profile["intercept"] + profile["slope"]*math.log(feature))
    minimum,maximum=profile["distance_support_m"]
    if not math.isfinite(value) or not minimum*(1-tolerance)<=value<=maximum*(1+tolerance):
        return None
    return value


class Motion:
    def __init__(self,settings):
        self.settings=settings
        self.reset()

    def reset(self):
        self.previous=None
        self.velocity=None
        self.distance_rate=None

    def update(self,t,x,y,distance):
        values=(t,x,y,distance)
        prior=self.previous
        self.previous=values
        if prior is None or not 0<t-prior[0]<=self.settings["max_gap_s"]:
            self.velocity=self.distance_rate=None
            return "UNKNOWN",None,None,"UNKNOWN"
        dt=t-prior[0]
        raw=((x-prior[1])/dt,(y-prior[2])/dt)
        a=self.settings["alpha"]
        self.velocity=raw if self.velocity is None else tuple(a*n+(1-a)*o for n,o in zip(raw,self.velocity))
        if prior[3] is not None and distance is not None:
            dr=(distance-prior[3])/dt
            self.distance_rate=dr if self.distance_rate is None else a*dr+(1-a)*self.distance_rate
        else:
            self.distance_rate=None
        vx,vy=self.velocity
        direction=("STATIONARY" if max(abs(vx),abs(vy))<=self.settings["deadband_px_s"] else
                   ("RIGHT" if vx>0 else "LEFT") if abs(vx)>=abs(vy) else ("DOWN" if vy>0 else "UP"))
        d=self.distance_rate
        deadband=self.settings["distance_deadband_m_s"]
        trend="UNKNOWN" if d is None else "APPROACHING" if d<-deadband else "RECEDING" if d>deadband else "STABLE"
        return direction,dict(horizontal_px_s=vx,vertical_px_s=vy),d,trend


def loss(last,shape,settings):
    """Directional heuristic; other evidence is insufficient to identify a cause."""
    if last and last["image_velocity"]:
        width=shape[1]
        margin=width*settings["edge_fraction"]
        x,_,r,_=last["bbox"]
        vx=last["image_velocity"]["horizontal_px_s"]
        minimum=settings["min_outward_px_s"]
        if x<=margin and vx < -minimum:
            return "LEFT","OUT_OF_VIEW","edge_and_outward_motion_heuristic"
        if r>=width-margin and vx > minimum:
            return "RIGHT","OUT_OF_VIEW","edge_and_outward_motion_heuristic"
    return "UNKNOWN","UNKNOWN","insufficient_visual_evidence"
