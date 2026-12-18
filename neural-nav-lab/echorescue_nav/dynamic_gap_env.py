"""Opt-in gap-aware development profile; legacy V6 remains reproducible."""
from .dynamic_env import DynamicEnv
from .dynamic_native import DynamicNativeEnv
from .dynamic_gap_tracking import GapAwareShield,GapAwarePlanner

class GapDynamicEnv(DynamicEnv):
    def reset(self,*,seed=None,options=None):
        observation,info=super().reset(seed=seed,options=options)
        self.shield=GapAwareShield(self);self.planner=GapAwarePlanner()
        return (self._planned(self._observe()) if self.dynamic_training else observation),info

class GapNativeEnv(DynamicNativeEnv):
    def reset(self,*,seed=None,options=None):
        observation,info=super().reset(seed=seed,options=options)
        self.shield=GapAwareShield(self)
        return observation,info
