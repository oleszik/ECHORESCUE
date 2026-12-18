"""Continuous local time search with stop backups; static map is only a guide."""
from types import SimpleNamespace
import numpy as np
from scipy.spatial import cKDTree
from .room_coherent_navigation import CoherentPlanner
from .room_refuge_navigation import RefugePlanner
from .room_refuge_hybrid_navigation import HybridRefugeAgent
from .room_timed_forecast import TimedForecast,primitives
from .room_timed_safety import TimedShield
from .robust_sensing import valid_frame

class TimedRoutePlanner(CoherentPlanner):
    def blocked(self,position):
        # Partition confirmed dynamic return history, retain static map/prior,
        # and omit future occupancy unions. Timing is checked by continuous MPC.
        original=self._static_only;self._static_only=True
        try:
            CoherentPlanner.blocked(self,position)
            tracks=self.tracker.tracks;self.tracker.tracks=[]
            try:return RefugePlanner.blocked(self,position)
            finally:self.tracker.tracks=tracks
        finally:self._static_only=original

class TimedAgent(HybridRefugeAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task)
        self.planner=TimedRoutePlanner(None if task is None else task['rooms'],None if task is None else task['doors'])
        self.sensor_view=SimpleNamespace(frame=None,sensor_age=np.inf,estimated_pos=np.zeros(3),prediction_acceleration=acceleration,proposed_control_plan=None)
        self.advisory=TimedShield(self.sensor_view);self.plan=np.zeros((18,3));self.predicted_trajectory=np.empty((0,3));self.requested_proposal=np.zeros(3);self.waiting_certified=False;self.search_nodes=0
    def potential(self,points,goal,route):
        points=np.atleast_2d(points);direct=np.linalg.norm(points-goal,axis=1)
        if len(route)<2:return direct
        route=np.asarray(route);length=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(route,axis=0),axis=1))]
        distance,index=cKDTree(route).query(points)
        return .6*direct+.4*(length[-1]-length[index]+2.*distance)
    def observed(self,points,origin):
        cells=self.planner.cell(points)
        return self.planner.seen[tuple(cells.T)]|(np.linalg.norm(points-origin,axis=1)<=.25)
    def search(self,position,velocity,goal,waypoint,cap):
        engine=TimedForecast(self.advisory.forecast);route=[position]+[np.asarray(p) for p in self.planner.path]
        base_cost=float(self.potential(position,goal,route)[0]);best=None;best_score=np.inf
        beams=[(position.copy(),velocity.copy(),np.empty((0,3)),np.inf)]
        zero=np.zeros((1,18,3));zr=engine.evaluate(zero,velocity)
        if engine.valid(zr,zero,cap)[0]:best=zero[0];best_score=float(self.potential(zr.positions[0,-1],goal,route)[0])-.03*min(zr.minimum[0],2.)
        vectors=primitives(cap);self.search_nodes=0
        for layer in range(4):
            pp=[];vv=[];uu=[];prefix=[];bounds=[]
            for p,v,controls,minimum in beams:
                toward=.8*(waypoint-p)-.2*v;toward*=min(1.,cap/max(np.linalg.norm(toward),1e-9))
                goalward=goal-p;goalward*=cap/max(np.linalg.norm(goalward),1e-9)
                candidates=np.vstack([vectors,toward,goalward]);candidates*=np.minimum(1.,cap/np.maximum(np.linalg.norm(candidates,axis=1),1e-9))[:,None]
                n=len(candidates);pp.extend(np.tile(p,(n,1)));vv.extend(np.tile(v,(n,1)));uu.extend(candidates);prefix.extend([controls]*n);bounds.extend([minimum]*n)
            if not pp:break
            p=np.asarray(pp);v=np.asarray(vv);u=np.asarray(uu);minimum=np.asarray(bounds);seen=np.ones(len(p),bool)
            for offset in range(3):
                p,v=engine.advance(p,v,u);future=(layer*3+offset+1)*.1
                minimum=np.minimum(minimum,np.minimum(engine.clearance(p,future),engine.clearance(p,future,True)))
                seen&=self.observed(p,position)
            valid=np.flatnonzero((minimum>=.65)&seen);self.search_nodes+=len(p)
            if not len(valid):break
            score=self.potential(p,goal,route)+.02*np.linalg.norm(u,axis=1)-.03*np.minimum(minimum,2.)
            order=valid[np.argsort(score[valid])]
            # Keep spatially different branches instead of pruning every detour.
            chosen=[];keys=set()
            for index in order:
                key=tuple(np.round(p[index]/.15).astype(int))
                if key not in keys:keys.add(key);chosen.append(int(index))
                if len(chosen)>=10:break
            check=list(dict.fromkeys([int(i) for i in order[:24]]+chosen+[int(valid[np.argmax(minimum[valid])])]))
            programs=[]
            for index in check:
                controls=np.vstack([prefix[index],np.tile(u[index],(3,1))]);program=np.zeros((18,3));program[:len(controls)]=controls;programs.append(program)
            programs=np.array(programs);result=engine.evaluate(programs,velocity);feasible=engine.valid(result,programs,cap)
            for j,index in enumerate(check):
                # Brake suffixes must also stay in observed space.
                if not feasible[j] or not self.observed(result.positions[j],position).all():continue
                value=float(self.potential(result.positions[j,-1],goal,route)[0])-.03*min(result.minimum[j],2.)
                if value<best_score:best_score=value;best=programs[j].copy()
            beams=[(p[i].copy(),v[i].copy(),np.vstack([prefix[i],np.tile(u[i],(3,1))]),float(minimum[i])) for i in chosen]
        return best,base_cost-best_score if best is not None else -np.inf
    def act(self,obs,position,goal,frame,age):
        position=np.asarray(position);goal=np.asarray(goal);velocity=np.asarray(obs[3:6],float)*2;self.control_target=goal.copy();self.waiting_certified=False
        self.sensor_view.frame=frame;self.sensor_view.sensor_age=age;self.sensor_view.estimated_pos=position.copy();self.sensor_view.proposed_control_plan=None
        cap,_=self.gate.update(frame,age);cap=min(cap,self.advisory.observe(velocity));self.coordinator.command_cap=cap
        if cap==0 or not valid_frame(frame):
            self.target=position.copy();self.requested_proposal=np.zeros(3);command,_=self.advisory.select(np.zeros(3),velocity);self.plan=self.advisory.selected_plan.copy();self.predicted_trajectory=self.advisory.plan_positions.copy();self.coordinator._mode('blocked_refuge',0. if frame is None else frame.stamp);return command*2
        self.planner.frame=frame;self.planner.tracker=self.advisory.tracker
        waypoint=self.waypoint(position,goal,frame);self.target=waypoint.copy()
        plan,progress=self.search(position,velocity,goal,waypoint,cap)
        self.requested_proposal=(np.zeros(3) if np.linalg.norm(goal-position)<.05 else self.proposal(obs,position,waypoint)) if plan is None else plan[0].copy()
        self.sensor_view.proposed_control_plan=plan;command,_=self.advisory.select(self.requested_proposal,velocity)
        self.plan=self.advisory.selected_plan.copy();self.predicted_trajectory=self.advisory.plan_positions.copy()
        waiting=bool(self.advisory.certified and np.linalg.norm(command)<1e-8 and np.all(np.abs(self.plan)<1e-8) and self.advisory.motion_hold_clearance>=1.)
        self.waiting_certified=waiting
        if waiting and np.linalg.norm(goal-position)>.45 and self.planner.path:
            self.coordinator.refuge=position.copy();self.coordinator.wait_steps+=1;mode='wait';self.control_target=position.copy()
        elif self.advisory.certified and progress>.03:
            if self.coordinator.mode!='cruise':self.coordinator.resumes+=1
            self.coordinator.refuge=None;mode='cruise'
        else:
            self.coordinator.refuge=None if not len(self.predicted_trajectory) else self.predicted_trajectory[-1].copy();self.coordinator.wait_steps+=1;mode='refuge' if self.advisory.certified else 'blocked_refuge'
            if self.coordinator.refuge is not None:self.control_target=self.coordinator.refuge.copy()
        self.coordinator._mode(mode,self.advisory.forecast.now,self.coordinator.refuge)
        return command*2
