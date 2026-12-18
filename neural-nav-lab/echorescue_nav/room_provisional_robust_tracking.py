"""Measured compact-object hypotheses before surface-motion confirmation.
Temporary caution is distinct from confirmed motion. No scene labels are used.
"""
from dataclasses import dataclass,field
from collections import deque
from types import SimpleNamespace
import numpy as np
from scipy.optimize import linear_sum_assignment
from .room_surface_safety import confirmed_motion

@dataclass
class Hypothesis:
    centre:np.ndarray
    half:np.ndarray
    stamp:float
    history:deque=field(default_factory=lambda:deque(maxlen=20))
    anchor:object=None
    moving:bool=False
    visible:bool=True

class RobustProvisionalBank:
    def __init__(self):
        self.states=[];self.last_stamp=-np.inf;self.planes={};self.emitted=[]
    def wall_supported(self,q,segments,stamp):
        for axis,value,lo,hi,observed in segments:
            if stamp-observed>.35:continue
            key=(axis,int(round(value/.15)))
            history=self.planes.setdefault(key,deque(maxlen=12))
            if not history or stamp>history[-1]:history.append(stamp)
            if len(history)>=4 and history[-1]-history[0]>=.3-1e-8 and q.half[axis]<=.3 and abs(q.centre[axis]-value)<.10 and lo-.2<=q.centre[1-axis]<=hi+.2:return True
        return False
    def update(self,tracks,segments,stamp,now,position):
        if stamp>self.last_stamp:
            self.last_stamp=stamp;self.states=[s for s in self.states if now-s.stamp<=30.]
            for s in self.states:s.visible=False
            candidates=[]
            for q in tracks:
                c=np.asarray(q.centre);h=np.asarray(q.half)
                if not np.isfinite(c).all() or not np.isfinite(h).all():continue
                if stamp-q.stamp>.15 or np.max(h[:2])>.45 or h[2]<.25 or not .65<c[2]<3.35 or np.linalg.norm(c-position)>4.2:continue
                if not getattr(q,'surface_motion',False) and self.wall_supported(q,segments,stamp):continue
                candidates.append(q)
            links={}
            if self.states and candidates:
                cost=np.array([[np.linalg.norm(s.centre[:2]-q.centre[:2]) for q in candidates] for s in self.states])
                links={j:i for i,j in zip(*linear_sum_assignment(cost)) if cost[i,j]<.45}
            for j,q in enumerate(candidates):
                if j in links:s=self.states[links[j]]
                else:
                    s=Hypothesis(q.centre.copy(),q.half.copy(),float(q.stamp));self.states.append(s)
                if q.stamp-s.stamp>.35:s.history.clear()
                if s.anchor is not None and np.linalg.norm(q.centre[:2]-s.anchor)>.18:s.anchor=None;s.history.clear()
                s.centre=q.centre.copy();s.half=q.half.copy();s.stamp=float(q.stamp);s.visible=True;s.moving|=bool(getattr(q,'surface_motion',False) and confirmed_motion(q))
                if not s.history or q.stamp>s.history[-1][0]:s.history.append((float(q.stamp),q.centre[:2].copy()))
                if not s.moving and s.anchor is None and len(s.history)>=8 and s.history[-1][0]-s.history[0][0]>=.7-1e-8:
                    t=np.array([v[0] for v in s.history]);p=np.array([v[1] for v in s.history]);t-=t.mean();v=np.sum(t[:,None]*(p-p.mean(0)),axis=0)/max(float(t@t),1e-8)
                    variance=float(np.sum((p-p.mean(0))**2));fit=1.-float(np.sum((p-p.mean(0)-t[:,None]*v)**2))/max(variance,1e-9)
                    jitter=np.linalg.norm(v)<=.15 and fit<.70
                    if np.linalg.norm(np.quantile(p,.9,axis=0)-np.quantile(p,.1,axis=0))<=.25 and (np.linalg.norm(v)<=.08 or jitter):s.anchor=np.median(p,axis=0)
            self.states=self.states[-64:]
            self.planes={k:v for k,v in self.planes.items() if stamp-v[-1]<=30.}
        emitted=[]
        for s in self.states:
            if now-s.stamp>.8 or (s.anchor is not None and not s.moving):continue
            retained=s.stamp<stamp-.05
            emitted.append(SimpleNamespace(centre=s.centre.copy(),half=np.maximum(s.half,[.5,.5,.4]),velocity=np.zeros(3),stamp=s.stamp,uncertain=True,retained=retained,visible=s.visible,observed_span=0. if not s.history else s.history[-1][0]-s.history[0][0]))
        self.emitted=emitted;return emitted

class RobustTemporalBank(RobustProvisionalBank):
    def __init__(self):super().__init__();self.extra_segments=[];self.trusted_segments=[]
    def wall_supported(self,q,segments,stamp):
        # The inherited tracker already treats these measured long spans as
        # structural walls. Do not invent dynamic hypotheses for their fragments.
        for axis,value,lo,hi,observed in self.trusted_segments:
            if stamp-observed<=.35 and q.half[axis]<=.3 and abs(q.centre[axis]-value)<.12 and lo-.2<=q.centre[1-axis]<=hi+.2:return True
        return super().wall_supported(q,self.extra_segments,stamp)
    def update(self,tracks,segments,stamp,now,position):
        self.trusted_segments=list(segments)
        return super().update(tracks,segments,stamp,now,position)
