"""Measured evidence association; fixed clutter keeps ordinary point guarding.
A raw novel return must overlap a measured track box within 0.15m to mark that
track uncertain. Unassociated raw hazards remain independently guarded.
No simulator labels, geometry or task goals enter this association.
"""
from types import SimpleNamespace
import numpy as np
from .room_surface_safety import confirmed_motion
from .room_coherent_safety import RoomCoherentShield

class AssociatedShield(RoomCoherentShield):
    def _risk_tracks(self,frame,now,position):
        self.risk_memory=[q for q in self.risk_memory if now-q.stamp<=.8]
        nearby=np.concatenate([p for t,p in self.cloud_hazards if now-t<=.7],axis=0) if any(now-t<=.7 for t,p in self.cloud_hazards) else np.empty((0,3))
        for q in self.tracker.tracks:
            if frame.stamp-q.stamp>.6 or np.linalg.norm(q.centre-position)>4.2:continue
            confirmed=confirmed_motion(q) and not self.tracker.is_static(q)
            near_closing=bool(len(nearby) and np.any(np.all(np.abs(nearby-q.centre)<q.half+.15,axis=1)))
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

    def select(self,command,velocity):
        if self.cap==0 or self.forecast is None or not np.all(np.isfinite(command)):
            self.last_command=np.zeros(3);self.certified=False;self.last_clearance=float('nan');self.brakes+=1
            return self.last_command.copy(),True
        e=self.env;cap=self.cap;now=self.forecast.now;tracks=self.forecast.tracks
        requested=np.asarray(command,float).copy();requested*=min(1.,cap/max(np.linalg.norm(requested),1e-9))
        candidates=[requested,np.zeros(3),np.clip(-np.asarray(velocity)/1.5,-cap,cap)]
        for speed in [min(.12,cap),min(.25,cap),cap]:
            for angle in np.arange(8)*np.pi/4:candidates.append([speed*np.cos(angle),speed*np.sin(angle),0.])
        # Full 3D escape authority: include vertical and 45-degree diagonal
        # setpoints before declaring the same forecast infeasible.
        for speed in [min(.12,cap),min(.25,cap),cap]:
            candidates.extend([[0.,0.,speed],[0.,0.,-speed]])
            for elevation in [-np.pi/4,np.pi/4]:
                for angle in np.arange(8)*np.pi/4:
                    candidates.append([speed*np.cos(elevation)*np.cos(angle),speed*np.cos(elevation)*np.sin(angle),speed*np.sin(elevation)])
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
                if minimum[best]>minimum[1]+.005 or (minimum[best]>=minimum[1]-1e-10 and end[best]>end[1]+.05):
                    index=best;self.best_effort_escapes+=1;self.emergency_mode='lidar_emergency'
            self.unavoidable+=1;self.brakes+=1
        self.certified=bool(np.isfinite(minimum[index]) and minimum[index]>=self.hard_clearance)
        if index==1 and minimum[1]<self.hard_clearance:self.unsafe_holds+=1
        if np.linalg.norm(candidates[index])>.01 and self.confirmed_count==0 and index!=0:self.unclassified_escapes+=1
        self.motion_vetoes+=int(bool(tracks or self.cloud_hazards) and index!=0)
        self.last_clearance=float(minimum[index]);self.last_command=candidates[index].copy();self.backup_mode='lidar'
        if np.linalg.norm(self.last_command)>1e-9 and self.last_clearance<self.hard_clearance:self.certified=False
        return self.last_command.copy(),bool(index!=0)
