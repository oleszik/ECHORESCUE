"""Respect measured legacy wall spans and accumulate short-span observations."""
from .room_provisional_settled_tracking import SettledProvisionalBank
class TemporalProvisionalBank(SettledProvisionalBank):
    def __init__(self):super().__init__();self.extra_segments=[];self.trusted_segments=[]
    def wall_supported(self,q,segments,stamp):
        # The inherited tracker already treats these measured long spans as
        # structural walls. Do not invent dynamic hypotheses for their fragments.
        for axis,value,lo,hi,observed in self.trusted_segments:
            if stamp-observed<=.35 and q.half[axis]<=.3 and abs(q.centre[axis]-value)<.12 and lo-.2<=q.centre[1-axis]<=hi+.2:return True
        return super().wall_supported(q,self.extra_segments,stamp)
    def update(self,tracks,segments,stamp,now,position):
        self.trusted_segments=list(segments)
        return super().update(tracks,segments,stamp,now,position)
