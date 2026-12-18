"""Independent registered-point collision guard for declared static room scenes.

This is a new candidate safety profile, not the qualified moving-traffic shield.
No goals, planner paths, simulator boxes or evaluator witnesses enter this guard.
"""
from collections import deque
from dataclasses import replace
import numpy as np
from .robust_sensing import valid_frame
from .outage_safety import FreshnessGate

class RoomStaticShield:
    def __init__(self,env,*,static_scene=False):
        if not static_scene:raise ValueError('Static room profile requires an explicit static-scene declaration')
        self.env=env;self.gate=FreshnessGate();self.clouds=deque(maxlen=5);self.last_stamp=None;self.last_command=np.zeros(3);self.last_clearance=np.inf;self.nominal_clearance=.75;self.hard_clearance=.65;self.emergency_mode='normal';self.backup_mode='hold';self.brakes=0;self.escapes=0;self.unavoidable=0;self.certified=True
    def filter(self,command,velocity,*args,**kwargs):
        e=self.env;frame=e.frame;self.emergency_mode='normal';self.backup_mode='hold';self.certified=True
        valid=valid_frame(frame);masked=None
        if valid:
            ranges=frame.ranges.copy();ranges[(~np.isfinite(ranges))|(ranges>=9.9)|(ranges<=.1)]=0.;masked=replace(frame,ranges=ranges)
        cap,entered=self.gate.update(masked,e.sensor_age)
        if entered:self.clouds.clear()
        if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(e.estimated_pos)) or not np.all(np.isfinite(command)):cap=0.
        if valid and valid_frame(masked) and e.sensor_age<=.35 and frame.stamp!=self.last_stamp:
            hit=masked.ranges>.1;points=frame.position+frame.offset+frame.rays[hit]*masked.ranges[hit,None]
            self.clouds.append((frame.stamp,points));self.last_stamp=frame.stamp
        if cap==0 or not self.clouds:
            self.last_command=np.zeros(3);self.brakes+=1;return self.last_command.copy(),True
        now=frame.stamp+e.sensor_age;cloud=[q for t,q in self.clouds if now-t<=.6]
        if not cloud:self.last_command=np.zeros(3);return self.last_command.copy(),True
        points=np.concatenate(cloud)-e.estimated_pos;points=points[np.linalg.norm(points,axis=1)<3.]
        if len(points):
            _,indices=np.unique(np.round(points/.02).astype(int),axis=0,return_index=True);points=points[indices]
        requested=np.asarray(command,float).copy();requested*=min(1.,cap/max(np.linalg.norm(requested),1e-9))
        candidates=[requested,np.zeros(3),np.clip(-np.asarray(velocity)/1.5,-cap,cap)]
        for speed in [min(.12,cap),min(.25,cap),cap]:
            for angle in np.arange(8)*np.pi/4:candidates.append([speed*np.cos(angle),speed*np.sin(angle),0.])
        candidates=np.asarray(candidates);norm=np.linalg.norm(candidates,axis=1);candidates*=np.minimum(1.,cap/np.maximum(norm,1e-9))[:,None]
        p=np.zeros_like(candidates);v=np.tile(velocity,(len(candidates),1));minimum=np.full(len(candidates),np.inf);end=minimum.copy()
        for _ in range(18):
            v+=np.clip((candidates*1.5-v)/.35,-getattr(e,'prediction_acceleration',3.),getattr(e,'prediction_acceleration',3.))*.1;p+=v*.1
            clearance=np.full(len(candidates),np.inf)
            if len(points):clearance=np.linalg.norm(p[:,None,:]-points[None,:,:],axis=2).min(1)
            xyz=p+e.estimated_pos;clearance=np.minimum(clearance,np.minimum(xyz-[.3,.3,.4],[9.7,9.7,3.6]-xyz).min(1));minimum=np.minimum(minimum,clearance);end=clearance
        feasible=minimum>=self.nominal_clearance
        if feasible.any():
            preference=-np.linalg.norm(candidates-requested,axis=1)+.02*np.minimum(minimum,2.);preference[~feasible]=-np.inf;index=int(np.argmax(preference))
        else:
            # Certified retreat/braking may use the unchanged 0.65 m hard floor.
            feasible=(minimum>=self.hard_clearance)&(end>=end[1]-.001)
            if feasible.any():
                preference=end+.2*minimum;preference[~feasible]=-np.inf;index=int(np.argmax(preference));self.emergency_mode='lidar_emergency';self.escapes+=1
            else:index=1;self.brakes+=1;self.certified=bool(np.linalg.norm(candidates[index])<1e-9)
        self.last_clearance=float(minimum[index]);self.last_command=candidates[index].copy();self.backup_mode='lidar'
        if np.linalg.norm(self.last_command)>1e-9 and self.last_clearance<self.hard_clearance:self.certified=False
        return self.last_command.copy(),bool(index!=0)
