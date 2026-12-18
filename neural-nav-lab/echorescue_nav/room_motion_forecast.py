"""Pure measured-motion forecast shared by independent planning/safety instances."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial import cKDTree

def readonly(value):
    result=np.array(value,dtype=float,copy=True);result.flags.writeable=False;return result

@dataclass(frozen=True)
class Risk:
    centre:np.ndarray
    half:np.ndarray
    velocity:np.ndarray
    stamp:float
    uncertain:bool
    retained:bool

class MotionForecast:
    def __init__(self,position,now,points,tracks,hazards,acceleration=3.,unknown_speed=.8):
        self.position=readonly(position);self.now=float(now);self.points=readonly(points);self.acceleration=float(acceleration);self.unknown_speed=float(unknown_speed)
        self.tracks=tuple(Risk(readonly(q.centre),readonly(q.half),readonly(q.velocity),float(q.stamp),bool(q.uncertain),bool(q.retained)) for q in tracks)
        self.hazards=tuple((float(t),readonly(p)) for t,p in hazards)
        self.point_tree=cKDTree(self.points) if len(self.points) else None
        self.hazard_trees=tuple((t,cKDTree(p),cKDTree(p[:,:2])) for t,p in self.hazards if len(p))
    def motion_clearance(self,positions,future,planar=False):
        xyz=np.atleast_2d(positions);minimum=np.full(len(xyz),np.inf)
        for q in self.tracks:
            duration=self.now-q.stamp+future;centre=q.centre+q.velocity*duration
            uncertainty=(self.unknown_speed if q.uncertain else .12)*duration
            delta=np.abs(xyz[:,:2]-centre[:2])-np.maximum(q.half[:2],[.30,.30])-uncertainty
            signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)
            minimum=np.minimum(minimum,signed)
        for stamp,tree,xy_tree in self.hazard_trees:
            distance=(xy_tree.query(xyz[:,:2])[0] if planar else tree.query(xyz)[0])-self.unknown_speed*(self.now-stamp+future)
            minimum=np.minimum(minimum,distance)
        return minimum
    def rollout(self,commands,velocity):
        commands=np.atleast_2d(commands);p=np.zeros_like(commands,dtype=float);v=np.tile(velocity,(len(commands),1));minimum=np.full(len(commands),np.inf);end=minimum.copy()
        for step in range(18):
            v+=np.clip((commands*1.5-v)/.35,-self.acceleration,self.acceleration)*.1;p+=v*.1
            xyz=p+self.position;clearance=self.motion_clearance(xyz,(step+1)*.1)
            if self.point_tree is not None:clearance=np.minimum(clearance,self.point_tree.query(p)[0])
            clearance=np.minimum(clearance,np.minimum(xyz-[0.,0.,0.],[10.,10.,4.]-xyz).min(1))
            minimum=np.minimum(minimum,clearance);end=clearance
        return minimum,end,p+self.position
    def hold_clearance(self,velocity,short_bound):
        point=self.position+np.asarray(velocity)*.35
        return min(float(short_bound),float(self.motion_clearance(point,2.4)[0]))
    def after_detection_loss(self,delay=.1):
        # Reserve for the same retained/unconfirmed state the independent guard
        # uses if the next 0.1s observation fails to maintain a confirmed track.
        # This is an extra planning reserve, never a relaxation of safety.
        risks=[Risk(q.centre,np.maximum(q.half,[.5,.5,.4]),np.zeros(3),q.stamp-delay,True,True) for q in self.tracks]
        return MotionForecast(self.position,self.now,self.points,risks,self.hazards,self.acceleration,self.unknown_speed)
    def projected_clearance(self,positions,horizon=1.8):
        # XY projection is a lower bound on 3D raw-return clearance. Blocking
        # every height with it is conservative; it cannot invent a safe overflight.
        minimum=np.full(len(positions),np.inf)
        for future in np.arange(.1,horizon+.05,.1):minimum=np.minimum(minimum,self.motion_clearance(positions,future,planar=True))
        return minimum
