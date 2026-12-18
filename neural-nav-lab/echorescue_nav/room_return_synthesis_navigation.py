"""Additional untrusted anchor-return programmes; frozen guard is authoritative."""
import numpy as np
from .room_lateral_navigation import LateralAgent


def return_programs(engine,position,velocity,anchor,cap):
    gains=[(2.,.55),(4.,.55),(8.,.55),(2.,1.),(4.,1.),(8.,1.),(2.,1.5),(4.,1.5),(8.,1.5)]
    programs=np.zeros((len(gains)+1,18,3))
    p=np.tile(position,(len(gains),1));v=np.tile(velocity,(len(gains),1))
    kp=np.array([k for k,d in gains])[:,None];kd=np.array([d for k,d in gains])[:,None]
    for step in range(12):
        u=kp*(anchor-p)-kd*v
        u*=np.minimum(1.,cap/np.maximum(np.linalg.norm(u,axis=1),1e-9))[:,None]
        programs[:-1,step]=u;p,v=engine.advance(p,v,u)
    # Constant-input endpoint solution for the unclipped plant, followed by
    # the same six braking steps. Actual clipped dynamics are always rechecked.
    a=1.-.1/.35
    drift=.1*sum(a**j for j in range(1,19))*np.asarray(velocity)
    weight=sum(.15*(1.-a**(18-j)) for j in range(12))
    u=(np.asarray(anchor)-position-drift)/weight
    u*=min(1.,cap/max(np.linalg.norm(u),1e-9));programs[-1,:12]=u
    return programs


class ReturnSynthesisAgent(LateralAgent):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.return_witness=dict(status='inactive')
    def search(self,position,velocity,goal,waypoint,cap):
        plan,progress=super().search(position,velocity,goal,waypoint,cap)
        self.return_witness=dict(status='inactive')
        anchor=self.advisory.anchor
        if anchor is None or (not self.advisory.reserve_retreat and plan is not None):return plan,progress
        engine=self.advisory.engine;plans=return_programs(engine,position,velocity,anchor,cap)
        result=engine.evaluate(plans,velocity);valid,reserve,error,_=self.advisory.admission(result,plans)
        valid=self.advisory.reserve_mask(valid,plans)
        valid &= np.array([self.observed(p,position).all() for p in result.positions])
        self.search_nodes+=len(plans)
        self.return_witness=dict(status='not_admissible',anchor=anchor.tolist(),candidate_count=len(plans),admissible_count=int(valid.sum()),minimum_endpoint_error_m=float(error.min()))
        if not valid.any():return plan,progress
        score=np.where(valid,-error+.02*np.minimum(reserve,2.),-np.inf);index=int(np.argmax(score));chosen=plans[index].copy()
        self.return_witness.update(status='proposed',index=index,first_command=chosen[0].tolist(),endpoint_error_m=float(error[index]),reserve_m=float(reserve[index]))
        axis=waypoint-position
        return chosen,float(chosen[0]@axis/max(np.linalg.norm(axis),1e-9))
