"""Development experiment: route footprints match independent safety envelopes."""
import numpy as np
from .dynamic_gap_tracking import GapAwarePlanner,GapAwareAgent
from .mapping import VoxelPlanner

class MatchedGapPlanner(GapAwarePlanner):
    def blocked(self,position):
        grid=VoxelPlanner.blocked(self,position)
        for t in self.tracker.tracks:
            if self.tracker.is_static(t) or t.count<3 or self.now-t.stamp>.7:continue
            half=np.maximum(t.half[:2],.45)+.75
            for future in (0.,.4):
                centre=t.centre[:2]+t.velocity[:2]*(self.now-t.stamp+future)
                lo=self.cell([centre[0]-half[0],centre[1]-half[1],0]);hi=self.cell([centre[0]+half[0],centre[1]+half[1],4])
                grid[lo[0]:hi[0]+1,lo[1]:hi[1]+1,:]=True
        c=self.cell(position)
        for d in ((0,0,0),(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)):
            q=c+d
            if np.all((q>=0)&(q<self.shape)) and not self.boundary[tuple(q)]:grid[tuple(q)]=False
        return grid

class MatchedGapAgent(GapAwareAgent):
    def __init__(self,model):super().__init__(model);self.planner=MatchedGapPlanner()
