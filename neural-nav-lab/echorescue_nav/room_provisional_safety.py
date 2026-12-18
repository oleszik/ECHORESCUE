"""Add provisional compact-object risks without weakening inherited risks."""
import numpy as np
from .room_reserve_safety import ReserveShield
from .room_provisional_tracking import ProvisionalBank
class ProvisionalShield(ReserveShield):
    def __init__(self,env):
        super().__init__(env);self.provisional_bank=ProvisionalBank();self.provisional_count=0;self.provisional_retained_count=0;self.provisional_hypotheses=[]
    def observe(self,velocity):
        self.provisional_count=0;self.provisional_retained_count=0;self.provisional_hypotheses=[]
        return super().observe(velocity)
    def _risk_tracks(self,frame,now,position):
        base=super()._risk_tracks(frame,now,position)
        candidates=self.provisional_bank.update(self.tracker.tracks,self.tracker.segments,frame.stamp,now,position)
        # The parent's confirmed/uncertain risks are always retained. A matching
        # parent risk already represents this object, so avoid duplicate proxies.
        extra=[q for q in candidates if not any(np.linalg.norm(q.centre[:2]-p.centre[:2])<.3 for p in base)]
        self.provisional_hypotheses=extra;self.provisional_count=len(extra);self.provisional_retained_count=sum(q.retained for q in extra)
        result=base+extra;self.confirmed_count=sum(not q.uncertain for q in result);self.uncertain_count=sum(q.uncertain for q in result);self.retained_count=sum(q.retained for q in result)
        return result
