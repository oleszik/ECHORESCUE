"""Early raw-cue retreat advice, checked by the unchanged independent guard."""
from types import SimpleNamespace
import numpy as np
from .room_return_region_navigation import ReturnRegionAgent,return_programs
from .room_raw_caution import find_cue
from .room_motion_forecast import MotionForecast,Risk
from .room_map_forecast import MapForecast
from .room_admission_forecast import AdmissionForecast
from .room_admission_safety import AdmissionShield

class RawCautionAgent(ReturnRegionAgent):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.caution_source=None;self.caution_until=-np.inf;self.caution_attempts={};self.caution_witness=dict(status='inactive')
    def search(self,position,velocity,goal,waypoint,cap):
        plan,progress=super().search(position,velocity,goal,waypoint,cap)
        advisory=self.advisory;f=advisory.forecast;now=f.now
        cue=find_cue(self.sensor_view.frame,now,position,waypoint,advisory.static_prior.boxes,advisory.map_observation.bias,advisory.map_observation.ready)
        if self.caution_source is not None and now>=self.caution_until:self.caution_source=None
        if self.caution_source is None and cue['count']:
            key=tuple(np.floor(np.array(cue['centre'])/.5).astype(int))
            if now-self.caution_attempts.get(key,-np.inf)>=2.:
                self.caution_source=cue.copy();self.caution_until=now+1.2;self.caution_attempts[key]=now
                if len(self.caution_attempts)>128:del self.caution_attempts[next(iter(self.caution_attempts))]
        self.caution_witness=dict(status='inactive',cue=cue)
        if self.caution_source is None:return plan,progress
        source=self.caution_source
        q=Risk(np.array(source['centre']),np.array([.5,.5,.4]),np.zeros(3),source['stamp'],True,False)
        args=(f.position,f.now,f.points,list(f.tracks)+[q],f.hazards,f.acceleration,f.unknown_speed)
        augmented=MapForecast(*args,f.map_boxes) if hasattr(f,'map_boxes') else MotionForecast(*args)
        extra=AdmissionForecast(augmented)
        history=np.array(advisory.refuges).reshape(-1,3)
        self.caution_witness.update(status='no_protected_retreat',source=source,until=self.caution_until)
        if not len(history):return plan,progress
        distance=np.linalg.norm(history-position,axis=1);reserve=extra.refuge_bounds(history)
        source_distance=np.linalg.norm(history[:,:2]-q.centre[:2],axis=1)
        eligible=(distance<=1.)&(reserve>=.65)&(source_distance>=np.linalg.norm(position[:2]-q.centre[:2])+.1)
        if not eligible.any():return plan,progress
        anchor=history[int(np.argmax(np.where(eligible,reserve-.1*distance,-np.inf)))].copy()
        plans=return_programs(extra,position,velocity,anchor,cap)
        rr=advisory.engine.evaluate(plans,velocity);valid,_,_,_=advisory.admission(rr,plans);valid=advisory.reserve_mask(valid,plans)
        er=extra.evaluate(plans,velocity)
        ev,res,err,_=AdmissionShield.admission(SimpleNamespace(engine=extra,cap=cap,anchor=anchor),er,plans)
        valid &= ev & np.array([self.observed(p,position).all() for p in rr.positions])
        self.search_nodes+=len(plans)
        self.caution_witness.update(status='not_admissible',anchor=anchor.tolist(),candidate_count=len(plans),admissible_count=int(valid.sum()))
        if not valid.any():return plan,progress
        index=int(np.argmax(np.where(valid,np.minimum(res,1.3)-.1*err,-np.inf)));chosen=plans[index].copy()
        self.caution_witness.update(status='proposed',first_command=chosen[0].tolist(),reserve_m=float(res[index]))
        axis=waypoint-position
        return chosen,float(chosen[0]@axis/max(np.linalg.norm(axis),1e-9))
