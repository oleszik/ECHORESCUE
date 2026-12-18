"""Small lateral observation proposals; independent mapped guard unchanged."""
import numpy as np
from .room_interval_navigation import MapPauseAgent


def lateral_targets(position,source,distance=.14):
    p=np.asarray(position,float);axis=np.asarray(source,float)-p
    normal=np.array([-axis[1],axis[0],0.]);length=np.linalg.norm(normal)
    if length<1e-8:return np.empty((0,3))
    normal/=length
    return np.array([p+distance*normal,p-distance*normal])


def target_programs(engine,position,velocity,targets,cap):
    programs=np.zeros((len(targets),18,3))
    p=np.tile(position,(len(targets),1));v=np.tile(velocity,(len(targets),1))
    for step in range(12):
        u=2.*(targets-p)-.55*v
        u*=np.minimum(1.,min(cap,.2)/np.maximum(np.linalg.norm(u,axis=1),1e-9))[:,None]
        programs[:,step]=u;p,v=engine.advance(p,v,u)
    return programs


class LateralAgent(MapPauseAgent):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.lateral_started=None;self.lateral_origin=None;self.lateral_choices=None;self.lateral_target=None
        self.lateral_witness=dict(status='inactive')
    def search(self,position,velocity,goal,waypoint,cap):
        unknown=[q for q in self.advisory.provisional_hypotheses if q.visible]
        now=self.advisory.forecast.now
        requested=self.observation_pause.request(now,position,bool(unknown))
        self.lateral_witness=dict(status='inactive',requested=requested)
        if requested:
            if self.lateral_started!=self.observation_pause.started:
                self.lateral_started=self.observation_pause.started;self.lateral_origin=np.asarray(position).copy();self.lateral_target=None
                source=min(unknown,key=lambda q:np.linalg.norm(q.centre-position)).centre if unknown else position
                self.lateral_choices=lateral_targets(position,source)
            targets=self.lateral_choices if self.lateral_target is None else self.lateral_target[None]
            self.lateral_witness.update(origin=self.lateral_origin.tolist(),displacement_m=float(np.linalg.norm(position-self.lateral_origin)),started=self.lateral_started)
            if len(targets):
                engine=self.advisory.engine;plans=target_programs(engine,position,velocity,targets,cap)
                result=engine.evaluate(plans,velocity);valid,reserve,_,_=self.advisory.admission(result,plans)
                valid=self.advisory.reserve_mask(valid,plans)
                valid &= np.array([self.observed(p,position).all() for p in result.positions])
                self.lateral_witness.update(candidate_count=len(plans),admissible_count=int(valid.sum()))
                if valid.any():
                    # Keep one selected side for the bounded observation period.
                    score=np.where(valid,reserve,-np.inf);index=int(np.argmax(score));self.lateral_target=targets[index].copy()
                    chosen=plans[index].copy();axis=waypoint-position
                    self.lateral_witness.update(status='proposed',target=self.lateral_target.tolist(),first_command=chosen[0].tolist(),endpoint=result.positions[index,-1].tolist(),reserve_m=float(reserve[index]))
                    self.observation_pause.status='lateral_proposed';self.search_nodes=len(plans)
                    return chosen,float(chosen[0]@axis/max(np.linalg.norm(axis),1e-9))
            self.lateral_witness['status']='not_admissible'
        # Original pause and route follower remain fallback proposals.
        plan,progress=super().search(position,velocity,goal,waypoint,cap)
        self.search_nodes+=int(requested)*2
        return plan,progress
