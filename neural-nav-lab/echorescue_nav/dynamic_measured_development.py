"""Development ablation: measured geometry route; independent motion-aware safety."""
from .dynamic_gap_tracking import GapAwarePlanner,GapAwareAgent
from .mapping import VoxelPlanner
class MeasuredPlanner(GapAwarePlanner):
    def blocked(self,position):return VoxelPlanner.blocked(self,position)
class MeasuredAgent(GapAwareAgent):
    def __init__(self,model):super().__init__(model);self.planner=MeasuredPlanner()
