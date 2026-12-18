"""Development: match predicted route footprint to safety, preserving map geometry."""
import numpy as np
from .dynamic_gap_tracking import GapAwarePlanner,GapAwareAgent
from .mapping import VoxelPlanner
class MatchedForecastPlanner(GapAwarePlanner):
    def blocked(self,position):
        grid=VoxelPlanner.blocked(self,position)
        for t in self.tracker.tracks:
            if self.tracker.is_static(t) or t.count<3 or np.linalg.norm(t.velocity)<.12 or self.now-t.stamp>.7:continue
            centre=t.centre+t.velocity*(self.now-t.stamp+.4)
            half=np.r_[np.maximum(t.half[:2],.45)+.75,t.half[2]+.65]
            lo,hi=self.cell(centre-half),self.cell(centre+half)
            grid[lo[0]:hi[0]+1,lo[1]:hi[1]+1,lo[2]:hi[2]+1]=True
        return grid
class MatchedForecastAgent(GapAwareAgent):
    def __init__(self,model):super().__init__(model);self.planner=MatchedForecastPlanner()
