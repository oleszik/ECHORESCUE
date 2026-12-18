"""Measured short spans suppress provisional wall-fragment hypotheses only."""
import numpy as np
from .room_provisional_safety import ProvisionalShield
from .room_provisional_wall_tracking import WallProvisionalBank,short_wall_spans
class WallProvisionalShield(ProvisionalShield):
    def __init__(self,env):
        super().__init__(env);self.provisional_bank=WallProvisionalBank();self.short_span_stamp=-np.inf
    def _risk_tracks(self,frame,now,position):
        if frame.stamp>self.short_span_stamp:
            hit=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)
            points=frame.position+frame.offset+frame.rays[hit]*frame.ranges[hit,None]
            self.provisional_bank.extra_segments=short_wall_spans(points,frame.stamp);self.short_span_stamp=frame.stamp
        return super()._risk_tracks(frame,now,position)
