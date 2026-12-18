"""Development waypoint follower with a small, explicit frozen-PPO residual."""
import numpy as np
from .room_refuge_navigation import RefugeAgent,RefugePlanner,TrafficCoordinator
from .robust_sensing import valid_frame

class HybridRefugePlanner(RefugePlanner):
    def static_blocked(self,position):
        # Refresh the measured dynamic-return cache, then omit only future
        # actor overlays for timed refuge-transit checking. Never erase the
        # known floor-plan prior, static hits or observed-free evidence.
        self.blocked(position);tracks=self.tracker.tracks
        self.tracker.tracks=[]
        try:return super().blocked(position)
        finally:self.tracker.tracks=tracks

class StaticTransitView:
    def __init__(self,planner):self.planner=planner
    def __getattr__(self,name):return getattr(self.planner,name)
    def blocked(self,position):return self.planner.static_blocked(position)

class HybridTrafficCoordinator(TrafficCoordinator):
    def __init__(self,acceleration=3.):
        super().__init__(acceleration);self.transit_only=False;self.moving_refuges=0
    def _mode(self,mode,now,point=None):
        if self.transit_only and mode=='refuge':mode='escape_flow'
        super()._mode(mode,now,point)
    def select_refuge(self,position,goal,planner,tracks,now,velocity=None):
        from .room_refuge_navigation import forecast
        from .room_recovery import observed_line_free
        view=StaticTransitView(planner);self.transit_only=False
        parked=super().select_refuge(position,goal,view,tracks,now,velocity)
        if parked is not None:return parked
        # When parking is impossible, an observed-free moving target may leave
        # the corridor early. Re-evaluate it every frame; it earns no search
        # completion and must satisfy the same independent physical guard.
        velocity=np.zeros(3) if velocity is None else velocity;grid=view.blocked(position)
        cells=np.argwhere(planner.seen & ~grid);points=planner.point(cells);delta=points-position;distance=np.linalg.norm(delta,axis=1)
        valid=(distance>=1.5)&(distance<=2.2)&(np.abs(delta[:,2])<=.3);points=points[valid];delta=delta[valid];distance=distance[valid]
        if not len(points):return None
        direction=(goal-position)/max(np.linalg.norm(goal-position),1e-9)
        score=(delta@direction)/np.maximum(distance,1e-9)
        best=None;best_score=-np.inf
        for index in np.argsort(-score)[:80]:
            point=points[index]
            if not observed_line_free(planner,position,point,grid):continue
            command=.5*delta[index]/distance[index]
            margin=forecast(position,velocity,command,tracks,now,acceleration=self.acceleration)
            if margin<.85:continue
            value=.4*score[index]+.5*min(margin,2.)
            if value>best_score:best=point.copy();best_score=value
        if best is not None:self.transit_only=True;self.moving_refuges+=1
        return best

class HybridRefugeAgent(RefugeAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task)
        self.planner=HybridRefugePlanner(None if task is None else task['rooms'],None if task is None else task['doors'])
        self.coordinator=HybridTrafficCoordinator(acceleration)
    def proposal(self,obs,position,waypoint):
        local=obs.copy();local[:3]=np.clip((waypoint-position)/10,-1,1)
        learned,_=self.model.predict(local,deterministic=True);learned=np.asarray(learned)
        learned*=min(1.,1./max(np.linalg.norm(learned),1e-9))
        velocity=np.asarray(obs[3:6])*2
        command=.8*(waypoint-position)-.2*velocity+.025*learned
        command*=min(1.,.5/max(np.linalg.norm(command),1e-9))
        return command
    def act(self,obs,position,goal,frame,age):
        self.control_target=np.asarray(position).copy();cap,entered=self.gate.update(frame,age)
        if entered:self.planner.tracker.tracks=[]
        if cap==0 or not valid_frame(frame) or not np.all(np.isfinite(position)):return np.zeros(3)
        self.planner.frame=frame;normal=self.waypoint(position,goal,frame);velocity=np.asarray(obs[3:6])*2
        requested=self.proposal(obs,position,normal)
        chosen=self.coordinator.target(position,goal,normal,self.planner,frame,frame.stamp+age,velocity,requested)
        self.control_target=chosen.copy()
        self.target=normal if self.coordinator.mode in ['cruise','following'] else self.waypoint(position,chosen,frame)
        if np.linalg.norm(self.target-position)<.05:return np.zeros(3)
        command=self.proposal(obs,position,self.target);cap=min(cap,self.coordinator.command_cap)
        command*=min(1.,cap/max(np.linalg.norm(command),1e-9))
        return command*2
