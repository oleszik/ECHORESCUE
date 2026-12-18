"""Development guard using the declared room boundary without double insetting.

The same 0.65 m hard distance is applied once to the known 10x10x4 geofence.
No actual-clearance, collision or other physical acceptance gate is reduced.

This experimental profile does not replace either qualified safety profile.
No goals, planner paths, simulator boxes or evaluator witnesses enter this guard.
"""
from collections import deque
from dataclasses import replace
import numpy as np
from .robust_sensing import valid_frame
from .outage_safety import FreshnessGate
from .dynamic_gap_tracking import GapAwareTracker

def confirmed_motion(track):
    """Require a sustained measured trend, not changing-face centroid jitter."""
    if np.max(track.half[:2])>.45:return False
    h=getattr(track,'history',[])
    if track.count<8 or len(h)<8 or h[-1][0]-h[0][0]<.7:return False
    times=np.array([v[0] for v in h]);values=np.array([v[1][:2] for v in h]);times-=times.mean();values-=values.mean(0)
    denominator=float(times@times)
    if denominator<1e-8:return False
    velocity=np.sum(times[:,None]*values,axis=0)/denominator
    variance=float(np.sum(values**2))
    if variance<.01 or np.linalg.norm(velocity)<.12:return False
    residual=float(np.sum((values-times[:,None]*velocity)**2))
    return bool(1.-residual/variance>=.70)

class RoomRefugeShield:
    def __init__(self,env):
        self.tracker=GapAwareTracker();self.track_count=0;self.motion_vetoes=0;self.retreat_until=-np.inf;self.escape_direction=None;self.anticipatory_retreats=0;self.unsafe_holds=0;self.best_effort_escapes=0;self.hold_clearance=np.inf
        self.env=env;self.gate=FreshnessGate();self.clouds=deque(maxlen=5);self.last_stamp=None;self.last_command=np.zeros(3);self.last_clearance=np.inf;self.nominal_clearance=.75;self.hard_clearance=.65;self.emergency_mode='normal';self.backup_mode='hold';self.brakes=0;self.escapes=0;self.unavoidable=0;self.certified=True
    def filter(self,command,velocity,*args,**kwargs):
        e=self.env;frame=e.frame;self.emergency_mode='normal';self.backup_mode='hold';self.certified=False;self.last_clearance=float('nan');self.hold_clearance=float('nan')
        valid=valid_frame(frame);masked=None
        if valid:
            ranges=frame.ranges.copy();ranges[(~np.isfinite(ranges))|(ranges>=9.9)|(ranges<=.1)]=0.;masked=replace(frame,ranges=ranges)
        cap,entered=self.gate.update(masked,e.sensor_age)
        if entered:self.clouds.clear();self.tracker=GapAwareTracker();self.retreat_until=-np.inf;self.escape_direction=None
        if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(e.estimated_pos)) or not np.all(np.isfinite(command)):cap=0.
        if valid and valid_frame(masked) and e.sensor_age<=.35 and frame.stamp!=self.last_stamp:
            hit=masked.ranges>.1;points=frame.position+frame.offset+frame.rays[hit]*masked.ranges[hit,None]
            self.clouds.append((frame.stamp,points));self.last_stamp=frame.stamp;self.tracker.update(masked)
        if cap==0 or not self.clouds:
            self.last_command=np.zeros(3);self.brakes+=1;return self.last_command.copy(),True
        now=frame.stamp+e.sensor_age;cloud=[q for t,q in self.clouds if now-t<=.6]
        if not cloud:self.last_command=np.zeros(3);return self.last_command.copy(),True
        points=np.concatenate(cloud)-e.estimated_pos;points=points[np.linalg.norm(points,axis=1)<3.]
        if len(points):
            _,indices=np.unique(np.round(points/.02).astype(int),axis=0,return_index=True);points=points[indices]
        tracks=[q for q in self.tracker.tracks if now-q.stamp<=.6 and confirmed_motion(q) and not self.tracker.is_static(q)]
        self.track_count=len(tracks)
        requested=np.asarray(command,float).copy();requested*=min(1.,cap/max(np.linalg.norm(requested),1e-9))
        candidates=[requested,np.zeros(3),np.clip(-np.asarray(velocity)/1.5,-cap,cap)]
        for speed in [min(.12,cap),min(.25,cap),cap]:
            for angle in np.arange(8)*np.pi/4:candidates.append([speed*np.cos(angle),speed*np.sin(angle),0.])
        candidates=np.asarray(candidates);norm=np.linalg.norm(candidates,axis=1);candidates*=np.minimum(1.,cap/np.maximum(norm,1e-9))[:,None]
        p=np.zeros_like(candidates);v=np.tile(velocity,(len(candidates),1));minimum=np.full(len(candidates),np.inf);end=minimum.copy()
        for step in range(18):
            v+=np.clip((candidates*1.5-v)/.35,-getattr(e,'prediction_acceleration',3.),getattr(e,'prediction_acceleration',3.))*.1;p+=v*.1
            clearance=np.full(len(candidates),np.inf)
            if len(points):clearance=np.linalg.norm(p[:,None,:]-points[None,:,:],axis=2).min(1)
            for q in tracks:
                # Tracker has no object identity or trajectory truth. Compact
                # stationary returns remain guarded by registered points.
                future=(step+1)*.1;duration=now-q.stamp+future
                centre=q.centre+q.velocity*duration
                uncertainty=.12*future
                half=np.maximum(q.half[:2],[.30,.30])+uncertainty
                delta=np.abs(p[:,:2]+e.estimated_pos[:2]-centre[:2])-half
                signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0)
                clearance=np.minimum(clearance,signed)
            xyz=p+e.estimated_pos;clearance=np.minimum(clearance,np.minimum(xyz-[0.,0.,0.],[10.,10.,4.]-xyz).min(1));minimum=np.minimum(minimum,clearance);end=clearance
        self.hold_clearance=float(minimum[1])
        # Look farther ahead for waiting than the unchanged 1.8 s command
        # certificate. Do not extend static wall rollouts beyond that horizon:
        # doing so assumes a constant command through planned room corners.
        for q in tracks:
            future=2.4;centre=q.centre+q.velocity*(now-q.stamp+future)
            delta=np.abs(e.estimated_pos[:2]+np.asarray(velocity)[:2]*.35-centre[:2])-np.maximum(q.half[:2],[.30,.30])-.12*future
            signed=np.linalg.norm(np.maximum(delta,0))+min(float(delta.max()),0.)
            self.hold_clearance=min(self.hold_clearance,float(signed))
        approaching=bool(tracks) and self.hold_clearance<1.05
        if approaching:self.retreat_until=now+.8
        retreat=bool(tracks) and now<self.retreat_until
        nominal=minimum>=self.nominal_clearance
        hard=minimum>=self.hard_clearance
        if retreat and hard.any():
            # Begin before the 0.65 m floor becomes infeasible. Prefer the
            # strongest minimum separation, then continuity of escape direction.
            q=min(tracks,key=lambda q:np.linalg.norm(q.centre[:2]-e.estimated_pos[:2]))
            axis=q.velocity[:2]/max(np.linalg.norm(q.velocity[:2]),1e-9)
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
            if tracks:
                score=minimum+.15*np.minimum(end,3.);best=int(np.argmax(score))
                if minimum[best]>minimum[1]+.02:
                    index=best;self.best_effort_escapes+=1;self.emergency_mode='lidar_emergency'
            self.unavoidable+=1;self.brakes+=1
        self.certified=bool(np.isfinite(minimum[index]) and minimum[index]>=self.hard_clearance)
        if index==1 and minimum[1]<self.hard_clearance:self.unsafe_holds+=1
        self.motion_vetoes+=int(bool(tracks) and index!=0)
        self.last_clearance=float(minimum[index]);self.last_command=candidates[index].copy();self.backup_mode='lidar'
        if np.linalg.norm(self.last_command)>1e-9 and self.last_clearance<self.hard_clearance:self.certified=False
        return self.last_command.copy(),bool(index!=0)
