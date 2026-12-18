"""Observed-map planning under the same forecast as an independent guard."""
from types import SimpleNamespace
import numpy as np
from scipy.ndimage import label
from .room_refuge_hybrid_navigation import HybridRefugeAgent,HybridRefugePlanner
from .room_coherent_safety import RoomCoherentShield
from .robust_sensing import valid_frame

class CoherentPlanner(HybridRefugePlanner):
    def __init__(self,rooms=None,doors=None):
        super().__init__(rooms,doors);self.forecast=None;self._static_only=False
        xy=np.stack(np.meshgrid((np.arange(self.shape[0])+.5)*self.res,(np.arange(self.shape[1])+.5)*self.res,indexing='ij'),axis=-1)
        self.xy_points=np.c_[xy.reshape(-1,2),np.zeros(self.shape[0]*self.shape[1])]
    def static_blocked(self,position):
        self._static_only=True
        try:return super().static_blocked(position)
        finally:self._static_only=False
    def arrival_target(self,position,goal,grid,components,component):
        # Preserve TrustedPlanner's existing <=0.4m planning arrival region.
        # The executive still checks the original physical <0.45m goal.
        if component==0:return None
        centre=self.cell(goal);key=tuple(centre)
        if not grid[key] and components[key]==component:return np.asarray(goal).copy()
        candidates=[]
        for dx in range(-2,3):
            for dy in range(-2,3):
                for dz in range(-2,3):
                    cell=centre+np.array([dx,dy,dz])
                    if np.any(cell<0) or np.any(cell>=self.shape):continue
                    key=tuple(cell);point=self.point(cell)
                    if not grid[key] and components[key]==component and np.linalg.norm(point-goal)<=.4:candidates.append(point)
        return min(candidates,key=lambda p:np.linalg.norm(p-position)+np.linalg.norm(p-goal)).copy() if candidates else None
    def blocked(self,position):
        grid=super().blocked(position)
        if self.forecast is not None and not self._static_only:
            clearance=self.forecast.projected_clearance(self.xy_points).reshape(tuple(self.shape[:2]))
            grid|=(clearance<.85)[:,:,None]
            # Permit an escape to be planned from the current cell, but do not
            # clear adjacent risk cells or known boundaries. Actual commands
            # still require the independent 1.8 s rollout.
            cell=tuple(self.cell(position))
            if not self.boundary[cell] and not self.prior[cell]:grid[cell]=False
        return grid

class CoherentAgent(HybridRefugeAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task)
        self.planner=CoherentPlanner(None if task is None else task['rooms'],None if task is None else task['doors'])
        self.sensor_view=SimpleNamespace(frame=None,sensor_age=np.inf,estimated_pos=np.zeros(3),prediction_acceleration=acceleration)
        self.advisory=RoomCoherentShield(self.sensor_view)
        self.staging=None;self.mission_goal=None;self.clear_frames=0;self.frame_stamp=None;self.waiting_certified=False;self.requested_proposal=np.zeros(3);self.route_forecast=None
    def staging_point(self,position,goal,grid,components,component):
        forecast=self.route_forecast
        valid=self.planner.seen & ~grid & (components==component)
        cells=np.argwhere(valid);points=self.planner.point(cells)
        points=points[np.abs(points[:,2]-position[2])<=.3]
        if not len(points):return None
        safe=forecast.motion_clearance(points,2.4,planar=True)>=1.18
        points=points[safe]
        if not len(points):return None
        score=np.linalg.norm(points-goal,axis=1)+.15*np.linalg.norm(points-position,axis=1)
        return points[int(np.argmin(score))].copy()
    def act(self,obs,position,goal,frame,age):
        position=np.asarray(position);goal=np.asarray(goal);velocity=np.asarray(obs[3:6],float)*2
        self.control_target=position.copy();self.waiting_certified=False;self.requested_proposal=np.zeros(3)
        self.sensor_view.frame=frame;self.sensor_view.sensor_age=age;self.sensor_view.estimated_pos=position.copy()
        cap,_=self.gate.update(frame,age);preview_cap=self.advisory.observe(velocity)
        self.coordinator.command_cap=min(cap,preview_cap)
        if cap==0 or preview_cap==0 or not valid_frame(frame) or not np.all(np.isfinite(position)):
            self.target=position.copy();self.coordinator._mode('blocked_refuge',0. if frame is None else frame.stamp)
            command,_=self.advisory.select(np.zeros(3),velocity);return command*2
        self.route_forecast=self.advisory.forecast.after_detection_loss()
        self.planner.frame=frame;self.planner.tracker=self.advisory.tracker;self.planner.forecast=self.route_forecast
        self.planner.update(position,frame.rays,frame.ranges)
        grid=self.planner.blocked(position);components,_=label(~grid);component=components[tuple(self.planner.cell(position))]
        arrival=self.planner.arrival_target(position,goal,grid,components,component)
        static_grid=self.planner.static_blocked(position);static_components,_=label(~static_grid);static_component=static_components[tuple(self.planner.cell(position))]
        static_arrival=self.planner.arrival_target(position,goal,static_grid,static_components,static_component)
        blocked=arrival is None and static_arrival is not None
        static_failure=arrival is None and static_arrival is None
        if self.mission_goal is None or np.linalg.norm(goal-self.mission_goal)>.1:
            self.mission_goal=goal.copy();self.staging=None;self.clear_frames=0;self.planner.path=[]
        fresh=frame.stamp!=self.frame_stamp;self.frame_stamp=frame.stamp
        if static_failure:self.staging=None;self.clear_frames=0
        if blocked:
            self.clear_frames=0
            keep=False
            if self.staging is not None:
                c=tuple(self.planner.cell(self.staging));keep=not grid[c] and components[c]==component and self.route_forecast.motion_clearance(self.staging,2.4,planar=True)[0]>=1.18
            if not keep:
                self.staging=self.staging_point(position,goal,grid,components,component);self.coordinator.selections+=int(self.staging is not None)
        elif self.staging is not None:
            if fresh:self.clear_frames+=1
            if self.clear_frames>=3:self.staging=None;self.clear_frames=0;self.coordinator.resumes+=1
        planning_goal=(goal.copy() if arrival is None else arrival.copy()) if self.staging is None and not blocked else (position.copy() if self.staging is None else self.staging.copy())
        if blocked or self.staging is not None:
            self.coordinator.refuge=None if self.staging is None else self.staging.copy()
            self.coordinator.wait_steps+=1
            mode='blocked_refuge' if self.staging is None else ('wait' if np.linalg.norm(position-self.staging)<.3 else 'refuge')
        else:self.coordinator.refuge=None;mode='cruise'
        self.coordinator._mode(mode,self.advisory.forecast.now,self.coordinator.refuge)
        self.control_target=planning_goal.copy();self.target=self.waypoint(position,planning_goal,frame)
        self.requested_proposal=np.zeros(3) if np.linalg.norm(self.target-position)<.05 else self.proposal(obs,position,self.target)
        command,_=self.advisory.select(self.requested_proposal,velocity)
        self.waiting_certified=bool(mode=='wait' and self.advisory.certified and self.route_forecast.motion_clearance(position+velocity*.35,2.4,planar=True)[0]>=1.)
        if mode=='wait' and not self.waiting_certified:self.coordinator._mode('refuge',self.advisory.forecast.now,self.coordinator.refuge)
        return command*2
