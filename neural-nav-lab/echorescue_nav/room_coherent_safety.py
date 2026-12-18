"""Independent guard with a separately instanced shared measured forecast.
No planner paths, goals, simulator geometry or actor identities enter safety.
"""
from collections import deque
from dataclasses import replace
import numpy as np
from .robust_sensing import valid_frame
from .room_surface_tracking import GapAwareTracker
from .room_surface_safety import RoomUncertainShield as PreviousShield
from .room_motion_forecast import MotionForecast

class RoomCoherentShield(PreviousShield):
    def __init__(self,env):
        super().__init__(env);self.forecast=None;self.cap=0.;self.motion_hold_clearance=float('nan')
    def observe(self,velocity):
        e=self.env;frame=e.frame;self.emergency_mode='normal';self.backup_mode='hold';self.certified=False;self.last_clearance=float('nan');self.hold_clearance=float('nan');self.forecast=None;self.cap=0.;self.motion_hold_clearance=float('nan')
        self.track_count=0;self.confirmed_count=0;self.uncertain_count=0;self.retained_count=0
        valid=valid_frame(frame);masked=None
        if valid:
            ranges=frame.ranges.copy();ranges[(~np.isfinite(ranges))|(ranges>=9.9)|(ranges<=.1)]=0.;masked=replace(frame,ranges=ranges)
        cap,entered=self.gate.update(masked,e.sensor_age)
        if entered:self.sector_counts[:]=0;self.clouds.clear();self.tracker=GapAwareTracker();self.retreat_until=-np.inf;self.escape_direction=None
        if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(e.estimated_pos)):cap=0.
        if valid and valid_frame(masked) and e.sensor_age<=.35 and frame.stamp!=self.last_stamp:
            hit=masked.ranges>.1;points=frame.position+frame.offset+frame.rays[hit]*masked.ranges[hit,None]
            self.tracker.update(masked)
            self._closing_returns(frame.stamp,points,e.estimated_pos)
            self.clouds.append((frame.stamp,points));self.last_stamp=frame.stamp
        if cap==0 or not self.clouds:
            return 0.
        now=frame.stamp+e.sensor_age;cloud=[q for t,q in self.clouds if now-t<=.6]
        if not cloud:return 0.
        points=np.concatenate(cloud)-e.estimated_pos;points=points[np.linalg.norm(points,axis=1)<3.]
        if len(points):
            _,indices=np.unique(np.round(points/.02).astype(int),axis=0,return_index=True);points=points[indices]
        tracks=self._risk_tracks(frame,now,e.estimated_pos)
        self.cloud_hazards=deque([(t,p) for t,p in self.cloud_hazards if now-t<=.7],maxlen=12)
        self.track_count=len(tracks)
        self.forecast=MotionForecast(e.estimated_pos,now,points,tracks,self.cloud_hazards,getattr(e,'prediction_acceleration',3.),self.unknown_speed_bound)
        self.cap=cap;return cap
    def filter(self,command,velocity,*args,**kwargs):
        self.observe(velocity)
        return self.select(command,velocity)
    def select(self,command,velocity):
        if self.cap==0 or self.forecast is None or not np.all(np.isfinite(command)):
            self.last_command=np.zeros(3);self.certified=False;self.last_clearance=float('nan');self.brakes+=1
            return self.last_command.copy(),True
        e=self.env;cap=self.cap;now=self.forecast.now;tracks=self.forecast.tracks
        requested=np.asarray(command,float).copy();requested*=min(1.,cap/max(np.linalg.norm(requested),1e-9))
        candidates=[requested,np.zeros(3),np.clip(-np.asarray(velocity)/1.5,-cap,cap)]
        for speed in [min(.12,cap),min(.25,cap),cap]:
            for angle in np.arange(8)*np.pi/4:candidates.append([speed*np.cos(angle),speed*np.sin(angle),0.])
        candidates=np.asarray(candidates);norm=np.linalg.norm(candidates,axis=1);candidates*=np.minimum(1.,cap/np.maximum(norm,1e-9))[:,None]
        minimum,end,_=self.forecast.rollout(candidates,velocity)
        self.hold_clearance=self.forecast.hold_clearance(velocity,minimum[1])
        self.motion_hold_clearance=float(self.forecast.motion_clearance(e.estimated_pos+np.asarray(velocity)*.35,2.4)[0])
        approaching=bool(tracks or self.cloud_hazards) and self.motion_hold_clearance<1.05
        if approaching:self.retreat_until=now+.8
        retreat=bool(tracks or self.cloud_hazards) and now<self.retreat_until
        nominal=minimum>=self.nominal_clearance
        hard=minimum>=self.hard_clearance
        if retreat and hard.any():
            # Begin before the 0.65 m floor becomes infeasible. Prefer the
            # strongest minimum separation, then continuity of escape direction.
            if tracks:
                q=min(tracks,key=lambda q:np.linalg.norm(q.centre[:2]-e.estimated_pos[:2]));axis=q.velocity[:2].copy()
                if np.linalg.norm(axis)<.05:axis=q.centre[:2]-e.estimated_pos[:2]
            else:axis=np.mean(np.concatenate([h for t,h in self.cloud_hazards]),axis=0)[:2]-e.estimated_pos[:2]
            axis=axis/max(np.linalg.norm(axis),1e-9)
            side=np.array([-axis[1],axis[0],0.])
            # Clear the occupant's travel corridor instead of repeatedly
            # retreating along it. Static measured clearance still vetoes walls.
            lateral=np.abs(candidates@side)/max(cap,1e-9)
            continuity=0. if self.escape_direction is None else candidates@self.escape_direction/max(cap,1e-9)
            score=.15*minimum+.10*np.minimum(end,3.)+.8*lateral+.2*continuity
            score[~hard]=-np.inf;index=int(np.argmax(score))
            self.emergency_mode='lidar_emergency';self.anticipatory_retreats+=1;self.escapes+=1
            if np.linalg.norm(candidates[index])>.05:self.escape_direction=candidates[index]/np.linalg.norm(candidates[index])
        elif nominal.any():
            preference=-np.linalg.norm(candidates-requested,axis=1)+.02*np.minimum(minimum,2.)
            preference[~nominal]=-np.inf;index=int(np.argmax(preference))
        elif hard.any():
            preference=minimum+.25*np.minimum(end,3.);preference[~hard]=-np.inf
            index=int(np.argmax(preference));self.emergency_mode='lidar_emergency';self.escapes+=1
        else:
            # Holding is not intrinsically safe in moving traffic. If all
            # candidates fail the bound, choose a measured improvement rather
            # than silently waiting for impact, and report it as uncertified.
            index=1
            if minimum[1]<self.hard_clearance:
                score=minimum+.15*np.minimum(end,3.);best=int(np.argmax(score))
                if minimum[best]>minimum[1]+.005:
                    index=best;self.best_effort_escapes+=1;self.emergency_mode='lidar_emergency'
            self.unavoidable+=1;self.brakes+=1
        self.certified=bool(np.isfinite(minimum[index]) and minimum[index]>=self.hard_clearance)
        if index==1 and minimum[1]<self.hard_clearance:self.unsafe_holds+=1
        if np.linalg.norm(candidates[index])>.01 and self.confirmed_count==0 and index!=0:self.unclassified_escapes+=1
        self.motion_vetoes+=int(bool(tracks or self.cloud_hazards) and index!=0)
        self.last_clearance=float(minimum[index]);self.last_command=candidates[index].copy();self.backup_mode='lidar'
        if np.linalg.norm(self.last_command)>1e-9 and self.last_clearance<self.hard_clearance:self.certified=False
        return self.last_command.copy(),bool(index!=0)
