"""Measured geometry route with independent motion-aware safety."""
from .dynamic_gap_tracking import GapAwarePlanner,GapAwareAgent
from .mapping import VoxelPlanner
class MeasuredPlanner(GapAwarePlanner):
    def blocked(self,position):return VoxelPlanner.blocked(self,position)
class MeasuredAgent(GapAwareAgent):
    def __init__(self,model):super().__init__(model);self.planner=MeasuredPlanner()

from .dynamic_gap_env import GapDynamicEnv
class MeasuredEnv(GapDynamicEnv):
    def reset(self,*,seed=None,options=None):
        observation,info=super().reset(seed=seed,options=options);self.planner=MeasuredPlanner()
        return (self._planned(self._observe()) if self.dynamic_training else observation),info
