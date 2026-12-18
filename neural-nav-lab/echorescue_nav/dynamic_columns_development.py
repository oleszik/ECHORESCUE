"""Development-only alignment of routing with safety's vertical object model."""
import numpy as np
from .dynamic_gap_tracking import GapAwarePlanner,GapAwareAgent

class ColumnGapPlanner(GapAwarePlanner):
    def blocked(self,position):
        grid=super().blocked(position)
        for t in self.tracker.tracks:
            if self.tracker.is_static(t) or t.count<3 or np.linalg.norm(t.velocity)<.12 or self.now-t.stamp>.7:continue
            centre=t.centre+t.velocity*(self.now-t.stamp+.4);half=t.half+np.array([.75,.75,.65])
            lo,hi=self.cell(centre-half),self.cell(centre+half)
            grid[lo[0]:hi[0]+1,lo[1]:hi[1]+1,:]=True
        return grid

class ColumnGapAgent(GapAwareAgent):
    def __init__(self,model):super().__init__(model);self.planner=ColumnGapPlanner()
