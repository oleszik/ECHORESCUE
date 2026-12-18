"""Measured wall support affects provisional hypotheses, never parent risks."""
from collections import deque
import numpy as np
from .room_provisional_safety import ProvisionalShield
from .room_provisional_temporal_tracking import TemporalProvisionalBank
from .room_provisional_angular_tracking import angular_wall_spans as short_wall_spans
class AngularProvisionalShield(ProvisionalShield):
    def __init__(self,env):
        super().__init__(env);self.provisional_bank=TemporalProvisionalBank();self.wall_frames=deque(maxlen=10);self.wall_stamp=-np.inf
    def _risk_tracks(self,frame,now,position):
        if frame.stamp>self.wall_stamp:
            hit=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)
            points=frame.position+frame.offset+frame.rays[hit]*frame.ranges[hit,None];self.wall_frames.append((frame.stamp,points))
            arrays=[p for t,p in self.wall_frames if frame.stamp-t<=.8]
            cloud=np.concatenate(arrays) if arrays else np.empty((0,3))
            if len(cloud):
                _,index=np.unique(np.round(cloud/.08).astype(int),axis=0,return_index=True);cloud=cloud[index]
            # Downsampling is only for structural-span evidence. Forecasts keep
            # all inherited sensor points and all original motion hypotheses.
            self.provisional_bank.extra_segments=short_wall_spans(cloud,frame.stamp);self.wall_stamp=frame.stamp
        return super()._risk_tracks(frame,now,position)
