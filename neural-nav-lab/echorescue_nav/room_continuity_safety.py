"""A separate, stricter admission contract preserving a measured return refuge."""
import numpy as np
from .room_interval_safety import MappedShield
from .room_refuge_continuity import return_certificate,witness,BLIND_MARGIN


class ContinuityShield(MappedShield):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.continuity_witness={};self.control_pose_reserve=float('nan')
    def _observe_continuity(self,velocity):
        cap=super().observe(velocity);self.control_pose_reserve=float('nan')
        if not cap or self.engine is None:return cap
        p=self.forecast.position;self.control_pose_reserve=float(self.engine.refuge_bounds(p)[0]);self.anchor=None
        if self.refuges:
            points=np.array(self.refuges);distance=np.linalg.norm(points-p,axis=1)
            repeated=np.repeat(points[:,None],7,axis=1);a,b=self.engine.bounds(repeated,np.arange(18,25)[None,:]*.1+BLIND_MARGIN);reserve=np.minimum(a.min(1),b.min(1))
            valid=(distance<=1.)&(reserve>=.65)
            if valid.any():
                score=reserve-.1*distance;score[~valid]=-np.inf;i=int(np.argmax(score));self.anchor=points[i].copy()
                self.reserve_retreat=bool(distance[i]>.35 or reserve[i]<.95)
        return cap
    def admission(self,result,programmes):
        valid,reserve,error,kind=super().admission(result,programmes)
        continuity=return_certificate(self.engine,np.asarray(programmes)[:,0],self._continuity_velocity,self.anchor,self.cap)
        return valid&continuity['passed'],reserve,error,kind
    def select(self,command,velocity):
        self._continuity_velocity=np.asarray(velocity,float).copy()
        answer=super().select(command,velocity)
        self.continuity_witness=witness(self.engine,self.last_command,velocity,self.anchor,self.cap)
        return answer
    def observe(self,velocity):
        self._continuity_velocity=np.asarray(velocity,float).copy()
        return self._observe_continuity(velocity)
