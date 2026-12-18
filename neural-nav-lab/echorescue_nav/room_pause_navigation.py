"""Observe compact unknowns while an independently admissible brake exists."""
import numpy as np
from .room_faces_strict_navigation import StrictFaceBackgroundAgent
from .room_observation_pause import ObservationPause

class PauseAgent(StrictFaceBackgroundAgent):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.observation_pause=ObservationPause()
    def act(self,*args,**kwargs):
        self.observation_pause.requested=False
        self.observation_pause.status='inactive'
        return super().act(*args,**kwargs)
    def search(self,position,velocity,goal,waypoint,cap):
        unknown=any(q.visible for q in self.advisory.provisional_hypotheses)
        requested=self.observation_pause.request(self.advisory.forecast.now,position,unknown)
        if requested:
            zero=np.zeros((1,18,3));result=self.advisory.engine.evaluate(zero,velocity)
            valid,_,_,_=self.advisory.admission(result,zero)
            valid=self.advisory.reserve_mask(valid,zero)
            if valid[0] and self.observed(result.positions[0],position).all():
                self.search_nodes=1;self.observation_pause.status='admissible'
                return zero[0],0.
            self.observation_pause.status='not_admissible'
        plan,progress=super().search(position,velocity,goal,waypoint,cap)
        self.search_nodes+=int(requested)
        return plan,progress
