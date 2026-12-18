"""Untrusted return proposals within the existing anchor-arrival region."""
import itertools
import numpy as np
from .room_return_synthesis_navigation import return_programs as centre_programs
from .room_lateral_navigation import LateralAgent


def return_programs(engine,position,velocity,anchor,cap):
    original=centre_programs(engine,position,velocity,anchor,cap)
    directions=np.array([v for v in itertools.product((-1.,0.,1.),repeat=3) if any(v)])
    directions/=np.linalg.norm(directions,axis=1)[:,None]
    offsets=np.concatenate([radius*directions for radius in (.1,.2,.29)])
    targets=np.asarray(anchor)+offsets
    a=1.-.1/.35
    drift=.1*sum(a**j for j in range(1,19))*np.asarray(velocity)
    weight=sum(.15*(1.-a**(18-j)) for j in range(12))
    u=(targets-position-drift)/weight
    u*=np.minimum(1.,cap/np.maximum(np.linalg.norm(u,axis=1),1e-9))[:,None]
    plans=np.zeros((len(targets),18,3));plans[:,:12]=u[:,None,:]
    return np.concatenate((original,plans))


class ReturnRegionAgent(LateralAgent):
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
        # All endpoint errors are checked by the unchanged admission rule.
        # Prefer finite reserve headroom instead of nearest anchor centre.
        score=np.where(valid,np.minimum(reserve,1.3)-.1*error,-np.inf)
        index=int(np.argmax(score));chosen=plans[index].copy()
        self.return_witness.update(status='proposed',index=index,first_command=chosen[0].tolist(),endpoint_error_m=float(error[index]),reserve_m=float(reserve[index]))
        axis=waypoint-position
        return chosen,float(chosen[0]@axis/max(np.linalg.norm(axis),1e-9))
