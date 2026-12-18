"""Same guard observation algorithm with an exact accelerated tracker."""
from collections import deque
from dataclasses import replace
import numpy as np
from .robust_sensing import valid_frame
from .room_motion_forecast import MotionForecast
from .room_fast_surface_tracking import GapAwareTracker
from .room_coherent_safety import RoomCoherentShield
from .room_face_strict_safety import StrictFaceBackgroundShield

class FastCoherentShield(RoomCoherentShield):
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

class FastStrictFaceShield(StrictFaceBackgroundShield,FastCoherentShield):
    def __init__(self,env):
        super().__init__(env);self.tracker=GapAwareTracker()
