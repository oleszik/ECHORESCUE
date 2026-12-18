"""Development guard using the declared room boundary without double insetting.

The same 0.65 m hard distance is applied once to the known 10x10x4 geofence.
No actual-clearance, collision or other physical acceptance gate is reduced.

This experimental profile does not replace either qualified safety profile.
No goals, planner paths, simulator boxes or evaluator witnesses enter this guard.
"""
from collections import deque
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
from .robust_sensing import valid_frame
from .outage_safety import FreshnessGate
from .room_uncertain_tracking import GapAwareTracker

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

class RoomUncertainShield:
    def __init__(self,env):
        self.static_memory=[];self.sector_counts=np.zeros(48,int);self.risk_memory=[];self.cloud_hazards=deque(maxlen=12);self.unknown_speed_bound=.8;self.confirmed_count=0;self.uncertain_count=0;self.retained_count=0;self.unclassified_escapes=0;self.cloud_approach_events=0;self.tracker=GapAwareTracker();self.track_count=0;self.motion_vetoes=0;self.retreat_until=-np.inf;self.escape_direction=None;self.anticipatory_retreats=0;self.unsafe_holds=0;self.best_effort_escapes=0;self.hold_clearance=np.inf
        self.env=env;self.gate=FreshnessGate();self.clouds=deque(maxlen=5);self.last_stamp=None;self.last_command=np.zeros(3);self.last_clearance=np.inf;self.nominal_clearance=.75;self.hard_clearance=.65;self.emergency_mode='normal';self.backup_mode='hold';self.brakes=0;self.escapes=0;self.unavoidable=0;self.certified=True
    def _stationary(self,q):
        h=getattr(q,'history',[])
        if q.count<8 or len(h)<8 or h[-1][0]-h[0][0]<.7:return False
        points=np.array([p for t,p in h])
        times=np.array([t for t,p in h]);times-=times.mean();values=points-points.mean(0)
        speed=np.linalg.norm(np.sum(times[:,None]*values,axis=0)/max(float(times@times),1e-9))
        return bool(np.linalg.norm(np.ptp(points,axis=0))<.18 and speed<.12)
    def _known_static_returns(self,points,stamp):
        known=np.zeros(len(points),bool)
        for axis,value,lo,hi,seen in self.tracker.segments:
            known|=(np.abs(points[:,axis]-value)<.10)&(points[:,1-axis]>=lo-.1)&(points[:,1-axis]<=hi+.1)
        for q in self.static_memory:
            if stamp-q.stamp<=.3:known|=np.all(np.abs(points-q.centre)<q.half+.15,axis=1)
        return known
    def _closing_returns(self,stamp,points,position):
        old=[(t,p) for t,p in self.clouds if .25<=stamp-t<=.65]
        if not old or not len(points):return
        _,past=max(old,key=lambda q:q[0])
        current=points-position;previous=past-position
        cn=np.linalg.norm(current,axis=1);pn=np.linalg.norm(previous,axis=1)
        cg=(cn>.1)&(cn<2.2)&(points[:,2]>.5)&(points[:,2]<3.4)&~self._known_static_returns(points,stamp)
        pg=pn>.1;current=current[cg];world=points[cg];cn=cn[cg];previous=previous[pg];pn=pn[pg]
        if not len(current) or not len(previous):return
        sectors=np.array([[np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)] for e in [-.6,0.,.6] for a in np.arange(16)*np.pi/8])
        ca=(current/cn[:,None])@sectors.T;pa=(previous/pn[:,None])@sectors.T
        new=np.array([np.quantile(cn[ca[:,i]>np.cos(.25)],.2) if np.any(ca[:,i]>np.cos(.25)) else np.inf for i in range(len(sectors))])
        prior=np.array([np.quantile(pn[pa[:,i]>np.cos(.25)],.2) if np.any(pa[:,i]>np.cos(.25)) else np.inf for i in range(len(sectors))])
        change=np.full_like(new,np.inf);np.subtract(prior,new,out=change,where=np.isfinite(new));changed=np.isfinite(new)&(change>.10)
        self.sector_counts=np.where(changed,self.sector_counts+1,0)
        changed&=(self.sector_counts>=2)|(change>.35)
        if not changed.any():return
        chosen=[]
        for sector in np.flatnonzero(changed):
            candidates=np.flatnonzero(ca[:,sector]>np.cos(.25))
            chosen.extend(candidates[np.argsort(cn[candidates])[:3]])
        if chosen:
            self.cloud_hazards.append((float(stamp),world[np.unique(chosen)].copy()));self.cloud_approach_events+=1
    def _risk_tracks(self,frame,now,position):
        self.risk_memory=[q for q in self.risk_memory if now-q.stamp<=.8]
        nearby=np.concatenate([p for t,p in self.cloud_hazards if now-t<=.7],axis=0) if any(now-t<=.7 for t,p in self.cloud_hazards) else np.empty((0,3))
        for q in self.tracker.tracks:
            if frame.stamp-q.stamp>.6 or np.linalg.norm(q.centre-position)>4.2:continue
            confirmed=confirmed_motion(q) and not self.tracker.is_static(q)
            near_closing=bool(len(nearby) and np.any(np.all(np.abs(nearby-q.centre)<q.half+.5,axis=1)))
            self.static_memory=[p for p in self.static_memory if now-p.stamp<=30.]
            anchors=[p for p in self.static_memory if np.linalg.norm(p.centre-q.centre)<.3]
            stationary=(self._stationary(q) or (bool(anchors) and not confirmed)) and not near_closing
            if stationary:
                self.static_memory=[p for p in self.static_memory if not any(p is a for a in anchors)]
                self.static_memory.append(SimpleNamespace(centre=anchors[0].centre.copy() if anchors else q.centre.copy(),half=anchors[0].half.copy() if anchors else q.half.copy(),stamp=float(q.stamp)))
                self.static_memory=self.static_memory[-32:]
            matches=[p for p in self.risk_memory if np.linalg.norm(p.centre-q.centre)<.8 and p.stamp<=q.stamp]
            self.risk_memory=[p for p in self.risk_memory if not any(p is x for x in matches)]
            if stationary:continue
            if not confirmed and not near_closing:continue
            self.risk_memory.append(SimpleNamespace(centre=q.centre.copy(),half=q.half.copy(),velocity=q.velocity.copy(),stamp=float(q.stamp),uncertain=not confirmed))
        self.risk_memory=self.risk_memory[-32:];risks=[]
        for q in self.risk_memory:
            retained=q.stamp<frame.stamp-.05;uncertain=q.uncertain or retained
            risks.append(SimpleNamespace(centre=q.centre,half=np.maximum(q.half,[.5,.5,.4]) if uncertain else q.half,velocity=np.zeros(3) if uncertain else q.velocity,stamp=q.stamp,uncertain=uncertain,retained=retained))
        self.confirmed_count=sum(not q.uncertain for q in risks);self.uncertain_count=sum(q.uncertain for q in risks);self.retained_count=sum(q.retained for q in risks)
        return risks
    def filter(self,command,velocity,*args,**kwargs):
        e=self.env;frame=e.frame;self.emergency_mode='normal';self.backup_mode='hold';self.certified=False;self.last_clearance=float('nan');self.hold_clearance=float('nan')
        self.track_count=0;self.confirmed_count=0;self.uncertain_count=0;self.retained_count=0
        valid=valid_frame(frame);masked=None
        if valid:
            ranges=frame.ranges.copy();ranges[(~np.isfinite(ranges))|(ranges>=9.9)|(ranges<=.1)]=0.;masked=replace(frame,ranges=ranges)
        cap,entered=self.gate.update(masked,e.sensor_age)
        if entered:self.sector_counts[:]=0;self.clouds.clear();self.tracker=GapAwareTracker();self.retreat_until=-np.inf;self.escape_direction=None
        if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(e.estimated_pos)) or not np.all(np.isfinite(command)):cap=0.
        if valid and valid_frame(masked) and e.sensor_age<=.35 and frame.stamp!=self.last_stamp:
            hit=masked.ranges>.1;points=frame.position+frame.offset+frame.rays[hit]*masked.ranges[hit,None]
            self.tracker.update(masked)
            self._closing_returns(frame.stamp,points,e.estimated_pos)
            self.clouds.append((frame.stamp,points));self.last_stamp=frame.stamp
        if cap==0 or not self.clouds:
            self.last_command=np.zeros(3);self.brakes+=1;return self.last_command.copy(),True
        now=frame.stamp+e.sensor_age;cloud=[q for t,q in self.clouds if now-t<=.6]
        if not cloud:self.last_command=np.zeros(3);return self.last_command.copy(),True
        points=np.concatenate(cloud)-e.estimated_pos;points=points[np.linalg.norm(points,axis=1)<3.]
        if len(points):
            _,indices=np.unique(np.round(points/.02).astype(int),axis=0,return_index=True);points=points[indices]
        tracks=self._risk_tracks(frame,now,e.estimated_pos)
        self.cloud_hazards=deque([(t,p) for t,p in self.cloud_hazards if now-t<=.7],maxlen=12)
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
                uncertainty=self.unknown_speed_bound*duration if q.uncertain else .12*duration
                half=np.maximum(q.half[:2],[.30,.30])+uncertainty
                delta=np.abs(p[:,:2]+e.estimated_pos[:2]-centre[:2])-half
                signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0)
                clearance=np.minimum(clearance,signed)
            for stamp,hits in self.cloud_hazards:
                distance=np.linalg.norm(p[:,None,:]-(hits-e.estimated_pos)[None,:,:],axis=2).min(1)
                clearance=np.minimum(clearance,distance-self.unknown_speed_bound*(now-stamp+(step+1)*.1))
            xyz=p+e.estimated_pos;clearance=np.minimum(clearance,np.minimum(xyz-[0.,0.,0.],[10.,10.,4.]-xyz).min(1));minimum=np.minimum(minimum,clearance);end=clearance
        self.hold_clearance=float(minimum[1])
        # Look farther ahead for waiting than the unchanged 1.8 s command
        # certificate. Do not extend static wall rollouts beyond that horizon:
        # doing so assumes a constant command through planned room corners.
        for q in tracks:
            future=2.4;centre=q.centre+q.velocity*(now-q.stamp+future)
            delta=np.abs(e.estimated_pos[:2]+np.asarray(velocity)[:2]*.35-centre[:2])-np.maximum(q.half[:2],[.30,.30])-(self.unknown_speed_bound*(now-q.stamp+future) if q.uncertain else .12*(now-q.stamp+future))
            signed=np.linalg.norm(np.maximum(delta,0))+min(float(delta.max()),0.)
            self.hold_clearance=min(self.hold_clearance,float(signed))
        for stamp,hits in self.cloud_hazards:
            gap=np.linalg.norm(e.estimated_pos+np.asarray(velocity)*.35-hits,axis=1).min()-self.unknown_speed_bound*(now-stamp+2.4)
            self.hold_clearance=min(self.hold_clearance,float(gap))
        approaching=bool(tracks or self.cloud_hazards) and self.hold_clearance<1.05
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
