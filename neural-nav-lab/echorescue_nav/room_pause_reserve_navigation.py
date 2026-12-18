"""Prefer next-step braking reserve before entering marginal measured space.

This is planner advice only. Frozen independent admission is authoritative.
"""
import numpy as np
from .room_clearance_navigation import ClearanceAgent


def choose_staging(valid,following,pause_reserve,reserve):
    """Keep mission preference among candidates with extra observation reserve."""
    eligible=valid & (pause_reserve>=1.15) & (reserve>=1.15)
    if eligible.any():
        score=np.where(eligible,following,-np.inf)
    else:
        # No new admission permission: choose the best measured reserve among
        # already admissible programmes, rather than inventing a safe waypoint.
        score=np.where(valid,np.minimum(pause_reserve,reserve)+.05*following,-np.inf)
    return int(np.argmax(score)) if valid.any() else None


class PauseReserveAgent(ClearanceAgent):
    def search(self,position,velocity,goal,waypoint,cap):
        plan,progress=super().search(position,velocity,goal,waypoint,cap)
        # Observation requests remain advisory; reselect when their future
        # reserve is marginal, even if the current brake is still admissible.
        requested=.8*(waypoint-position)-.2*velocity
        requested*=min(1.,cap/max(np.linalg.norm(requested),1e-9))
        plans,_=self.advisory.candidate_programs(requested,velocity)
        engine=self.advisory.engine;result=engine.evaluate(plans,velocity)
        valid,reserve,_,_=self.advisory.admission(result,plans)
        valid=self.advisory.reserve_mask(valid,plans)
        valid &= np.array([self.observed(p,position).all() for p in result.positions])
        # Counterfactual: execute only the first command, then brake for the
        # remaining horizon. Account for the inherited detection-loss model.
        brakes=np.zeros_like(plans);brakes[:,0]=plans[:,0]
        stopped=engine.evaluate(brakes,velocity)
        pause_reserve=engine.extension_bounds(stopped)
        pause_reserve=np.minimum(pause_reserve,stopped.minimum)
        following=-np.linalg.norm(plans[:,0]-requested,axis=1)+.02*np.minimum(result.minimum,2.)
        index=choose_staging(valid,following,pause_reserve,reserve)
        self.search_nodes+=2*len(plans)
        if index is None:return plan,progress
        chosen=plans[index].copy();axis=waypoint-position
        return chosen,float(chosen[0]@axis/max(np.linalg.norm(axis),1e-9))
