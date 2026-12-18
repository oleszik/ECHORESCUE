"""A bounded candidate planner with independent refuge admission at execution."""
import numpy as np
from .room_timed_navigation import TimedAgent
from .room_admission_safety import AdmissionShield
class AdmissionAgent(TimedAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=AdmissionShield(self.sensor_view)
    def search(self,position,velocity,goal,waypoint,cap):
        # First motion follows the static route; the remaining programme is an
        # independently checked backup, not a promise to execute it open loop.
        requested=.8*(waypoint-position)-.2*velocity
        requested*=min(1.,cap/max(np.linalg.norm(requested),1e-9))
        plans,_=self.advisory.candidate_programs(requested,velocity);engine=self.advisory.engine;result=engine.evaluate(plans,velocity)
        valid,_,_,_=self.advisory.admission(result,plans)
        valid&=np.array([self.observed(p,position).all() for p in result.positions]);self.search_nodes=len(plans)
        if not valid.any():return None,-np.inf
        score=-np.linalg.norm(plans[:,0]-requested,axis=1)+.02*np.minimum(result.minimum,2.)
        score[~valid]=-np.inf;index=int(np.argmax(score));plan=plans[index].copy()
        direction=waypoint-position;progress=float(plan[0]@direction/max(np.linalg.norm(direction),1e-9))
        return plan,progress
