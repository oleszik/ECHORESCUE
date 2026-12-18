"""Development-only static support from measured points on confirmed spans."""
import numpy as np
from .dynamic_gap_tracking import GapAwareTracker,GapAwarePlanner,GapAwareAgent,GapAwareShield
from .robust_sensing import valid_frame

class SpanSupportTracker(GapAwareTracker):
    def update(self,frame):
        before=self.last_stamp;super().update(frame)
        if not valid_frame(frame) or self.last_stamp==before:return
        valid=(frame.ranges>.05)&(frame.ranges<9.95)&np.isfinite(frame.ranges)
        points=frame.position+frame.offset+frame.rays[valid]*frame.ranges[valid,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        supported=np.zeros(len(points),bool)
        for axis,value,lo,hi,stamp in self.segments:
            supported|=(np.abs(points[:,axis]-value)<.25)&(points[:,1-axis]>=lo-.65)&(points[:,1-axis]<=hi+.65)
        for track in self.tracks:
            if track.stamp!=frame.stamp:continue
            inside=np.all(np.abs(points[:,:2]-track.centre[:2])<=track.half[:2]+.1,axis=1)
            track.static_support=float(supported[inside].mean()) if inside.any() else 0.
    def is_static(self,track):return getattr(track,'static_support',0.)>=.7 or super().is_static(track)

class SpanSupportPlanner(GapAwarePlanner):
    def __init__(self):super().__init__();self.tracker=SpanSupportTracker()
class SpanSupportAgent(GapAwareAgent):
    def __init__(self,model):super().__init__(model);self.planner=SpanSupportPlanner()
class SpanSupportShield(GapAwareShield):
    def __init__(self,env):super().__init__(env);self.tracker=SpanSupportTracker()
