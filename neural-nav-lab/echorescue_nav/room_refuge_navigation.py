"""Measured-map traffic waiting/refuge coordination around the frozen PPO.

Only registered LiDAR, estimated position/velocity and mission goals are inputs.
No simulator actor identity, boxes, paths or evaluation witness enter planning.
"""
from collections import deque
import numpy as np
from .room_recovery import TrustedPlanner,observed_line_free
from .room_refuge_safety import confirmed_motion
from .outage_safety import FreshnessGate
from .robust_sensing import valid_frame

class RefugePlanner(TrustedPlanner):
    def __init__(self,rooms=None,doors=None):
        super().__init__()
        axes=[(np.arange(n)+.5)*self.res for n in self.shape]
        points=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1)
        # Known room volume, margin applied once. All planned cell centres
        # satisfy the guard's 0.65 m hard geofence with 0.10 m reserve.
        self.boundary=np.any((points<.75)|(points>self.size-.75),axis=-1)
        self.prior=np.zeros_like(self.boundary)
        if rooms is not None:
            # Supplied floor-plan room extents and portal centres only. The
            # declared task contract guarantees >=2.6 m portals. Hidden clutter
            # and moving bodies remain entirely sensor-derived.
            if doors is None or len(doors)!=len(rooms)-1:raise ValueError('Missing supplied portal centres')
            for i,y in enumerate(doors):
                left=float(rooms[i][1][0]);right=float(rooms[i+1][0][0])
                slab=(points[...,0]>=left-.75)&(points[...,0]<=right+.75)
                wall=(points[...,1]<=y-1.3+.75)|(points[...,1]>=y+1.3-.75)
                self.prior|=slab&wall

    def blocked(self,position):
        from .mapping import VoxelPlanner
        now=self.frame.stamp if self.frame is not None else 0.
        if not hasattr(self,'moving_returns'):self.moving_returns=deque(maxlen=80);self.motion_stamp=None
        tracks=[q for q in self.tracker.tracks if now-q.stamp<=.6 and confirmed_motion(q) and not self.tracker.is_static(q)]
        if self.motion_stamp!=now:
            self.motion_stamp=now
            for q in tracks:self.moving_returns.append((now,q.centre.copy(),q.half.copy()))
        # Partition confirmed moving returns from static memory. This does not
        # invent seen/free cells, and the original occupancy is never mutated.
        original=self.occupied;self.occupied=original.copy()
        for stamp,centre,half in self.moving_returns:
            if now-stamp>6.:continue
            lo,hi=self.cell(centre-half-.2),self.cell(centre+half+.2)
            region=np.s_[lo[0]:hi[0]+1,lo[1]:hi[1]+1,lo[2]:hi[2]+1]
            self.occupied[region]=False
        try:grid=VoxelPlanner.blocked(self,position)
        finally:self.occupied=original
        # Immediate predicted occupancy remains blocked. Temporal crossing and
        # following windows are handled by the measured traffic coordinator.
        for q in tracks:
            centre=q.centre+q.velocity*(now-q.stamp+.6);half=q.half+np.array([.75,.75,.65])
            lo,hi=self.cell(centre-half),self.cell(centre+half)
            grid[lo[0]:hi[0]+1,lo[1]:hi[1]+1,lo[2]:hi[2]+1]=True
        return grid|self.prior


def separation(points,tracks,now,horizon=3.):
    """Measured XY distance from conservative, time-projected compact bodies."""
    points=np.atleast_2d(points);margin=np.full(len(points),np.inf)
    for q in tracks:
        for future in np.linspace(0,horizon,7):
            centre=q.centre+q.velocity*(now-q.stamp+future)
            delta=np.abs(points[:,:2]-centre[:2])-np.maximum(q.half[:2],[.3,.3])-.12*future
            signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)
            margin=np.minimum(margin,signed)
    return margin

def forecast(position,velocity,command,tracks,now,target=None,acceleration=3.):
    p=np.asarray(position).copy();v=np.asarray(velocity).copy();minimum=np.inf
    for step in range(30):
        c=np.asarray(command).copy()
        if target is not None:
            c=np.clip(.8*(target-p)-.2*v,-.5,.5);c*=min(1.,.5/max(np.linalg.norm(c),1e-9))
        v+=np.clip((c*1.5-v)/.35,-acceleration,acceleration)*.1;p+=v*.1
        future=(step+1)*.1
        for q in tracks:
            centre=q.centre+q.velocity*(now-q.stamp+future)
            delta=np.abs(p[:2]-centre[:2])-np.maximum(q.half[:2],[.3,.3])-.12*future
            minimum=min(minimum,float(np.linalg.norm(np.maximum(delta,0))+min(delta.max(),0.)))
    return minimum

class TrafficCoordinator:
    def __init__(self,acceleration=3.):
        self.acceleration=acceleration;self.mode='cruise';self.refuge=None;self.selected_at=0.;self.clear_frames=0;self.last_stamp=None
        self.command_cap=.5;self.follow_steps=0;self.events=[];self.trail=deque(maxlen=150);self.wait_steps=0;self.selections=0;self.resumes=0
    def _mode(self,mode,now,point=None):
        if mode!=self.mode:self.events.append(dict(mode=mode,stamp=float(now),refuge=None if point is None else np.asarray(point).tolist()))
        self.mode=mode
    def tracks(self,planner,now):
        return [q for q in planner.tracker.tracks if now-q.stamp<=.6 and confirmed_motion(q) and not planner.tracker.is_static(q)]
    def select_refuge(self,position,goal,planner,tracks,now,velocity=None):
        grid=planner.blocked(position)
        velocity=np.zeros(3) if velocity is None else velocity
        # Restrict to measured free, collision-inflated cells and short visible
        # segments. Unknown map cells cannot be declared safe parking places.
        cells=np.argwhere(planner.seen & ~grid);points=planner.point(cells)
        delta=points-position;distance=np.linalg.norm(delta,axis=1)
        points=points[(distance>=.55)&(distance<=2.0)&(np.abs(delta[:,2])<=.3)]
        if self.trail:
            history=np.array(self.trail);points=np.vstack((points,history[np.linalg.norm(history-position,axis=1)<=2.0]))
        if not len(points):return None
        gap=separation(points,tracks,now,3.);good=gap>=1.05
        points=points[good];gap=gap[good]
        if not len(points):return None
        # Prefer positions that clear the travel corridor, then short detours.
        direction=(goal-position)/max(np.linalg.norm(goal-position),1e-9)
        q=min(tracks,key=lambda q:np.linalg.norm(q.centre-position)) if tracks else None
        axis=np.array([1.,0.,0.]) if q is None else q.velocity/max(np.linalg.norm(q.velocity),1e-9)
        side=np.array([-axis[1],axis[0],0.]);delta=points-position
        score=.25*np.minimum(gap,2.)+.9*np.abs(delta@side)-.25*np.linalg.norm(delta,axis=1)+.35*(delta@direction)
        for index in np.argsort(-score)[:40]:
            point=points[index]
            if np.any(point<.75) or np.any(point>planner.size-.75):continue
            if observed_line_free(planner,position,point,grid) and forecast(position,velocity,np.zeros(3),tracks,now,target=point,acceleration=self.acceleration)>=.85:return point.copy()
        return None
    def target(self,position,goal,normal,planner,frame,now,velocity=None,requested=None):
        position=np.asarray(position);goal=np.asarray(goal)
        if not self.trail or np.linalg.norm(position-self.trail[-1])>=.35:self.trail.append(position.copy())
        tracks=self.tracks(planner,now)
        velocity=np.zeros(3) if velocity is None else np.asarray(velocity)
        requested=np.clip(.8*(normal-position)-.2*velocity,-.5,.5) if requested is None else np.asarray(requested).copy()
        requested*=min(1.,.5/max(np.linalg.norm(requested),1e-9))
        self.command_cap=.5
        margin=forecast(position,velocity,requested,tracks,now,acceleration=self.acceleration)
        conflict=bool(tracks) and margin<1.1
        # Following a receding occupant can be safe even when its swept volume
        # overlaps a future route. Bound requested speed below measured flow.
        follow=False;flow_cap=.5;direction=(goal-position)/max(np.linalg.norm(goal-position),1e-9)
        for q in tracks:
            speed=float(q.velocity@direction);ahead=float((q.centre-position)@direction)
            if speed<=.12 or ahead<=1.4 or speed/max(np.linalg.norm(q.velocity),1e-9)<.7:continue
            cap=min(.5,.85*speed/1.5);slow=requested*min(1.,cap/max(np.linalg.norm(requested),1e-9))
            if forecast(position,velocity,slow,tracks,now,acceleration=self.acceleration)>=1.05:follow=True;flow_cap=min(flow_cap,cap)
        can_resume=not conflict or follow
        fresh=frame.stamp!=self.last_stamp;self.last_stamp=frame.stamp
        if self.mode not in ['cruise','following']:
            self.wait_steps+=1
            refuge_safe=self.refuge is not None and (not tracks or separation(self.refuge,tracks,now,3.)[0]>=1.0)
            if not refuge_safe or now-self.selected_at>12.:
                self.refuge=self.select_refuge(position,goal,planner,tracks,now,velocity) if tracks else None
                self.selected_at=now;self.selections+=int(self.refuge is not None)
            if fresh:self.clear_frames=self.clear_frames+1 if can_resume else 0
            if self.clear_frames>=3:
                self.refuge=None;self.clear_frames=0;self.resumes+=1;self._mode('following' if follow and conflict else 'cruise',now)
            elif self.refuge is not None:
                self._mode('wait' if np.linalg.norm(position-self.refuge)<.3 else 'refuge',now,self.refuge)
                return self.refuge.copy()
            else:
                self._mode('blocked_refuge',now)
                return position.copy()
        if follow and conflict:
            self.command_cap=flow_cap;self.follow_steps+=1;self._mode('following',now)
            return goal.copy()
        if conflict:
            self.refuge=self.select_refuge(position,goal,planner,tracks,now,velocity);self.selected_at=now;self.clear_frames=0
            self.selections+=int(self.refuge is not None)
            self._mode('refuge' if self.refuge is not None else 'blocked_refuge',now,self.refuge)
            return position.copy() if self.refuge is None else self.refuge.copy()
        self._mode('cruise',now)
        return goal.copy()

class RefugeAgent:
    def __init__(self,model,acceleration=3.,task=None):
        self.model=model;self.planner=RefugePlanner(None if task is None else task['rooms'],None if task is None else task['doors']);self.gate=FreshnessGate();self.coordinator=TrafficCoordinator(acceleration)
        self.control_target=None;self.last_plan_goal=None;self.target=None
    def waypoint(self,position,goal,frame):
        if self.last_plan_goal is None or np.linalg.norm(goal-self.last_plan_goal)>.1:self.planner.path=[];self.last_plan_goal=np.asarray(goal).copy()
        return self.planner.waypoint(position,goal,frame.rays,frame.ranges)
    def act(self,obs,position,goal,frame,age):
        self.control_target=np.asarray(position).copy()
        cap,entered=self.gate.update(frame,age)
        if entered:self.planner.tracker.tracks=[]
        if cap==0 or not valid_frame(frame) or not np.all(np.isfinite(position)):return np.zeros(3)
        self.planner.frame=frame;normal=self.waypoint(position,goal,frame)
        now=frame.stamp+age
        velocity=np.asarray(obs[3:6])*2
        local=obs.copy();local[:3]=np.clip((normal-position)/10,-1,1)
        normal_action,_=self.model.predict(local,deterministic=True);normal_action=np.asarray(normal_action)
        request=normal_action*.5
        if np.linalg.norm(goal-position)<1.:request=np.clip(.8*(goal-position)-.2*velocity,-.5,.5)
        chosen=self.coordinator.target(position,goal,normal,self.planner,frame,now,velocity,request)
        self.control_target=chosen.copy()
        self.target=normal if self.coordinator.mode in ['cruise','following'] else self.waypoint(position,chosen,frame)
        if np.linalg.norm(self.target-position)<.05:return np.zeros(3)
        if self.coordinator.mode in ['cruise','following']:action=normal_action
        else:
            local[:3]=np.clip((self.target-position)/10,-1,1);action,_=self.model.predict(local,deterministic=True);action=np.asarray(action)
        cap=min(cap,self.coordinator.command_cap)
        return action*min(1.,2*cap/max(np.linalg.norm(action),1e-9))
