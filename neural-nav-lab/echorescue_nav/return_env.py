"""V12 opt-in CPU and native adapters; unchanged worlds, sensing and policy."""
from .conflict_env import ConflictEnv
from .conflict_native import ConflictNativeEnv
from .return_safety import ReturnShield
class ReturnEnv(ConflictEnv):
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options)
        if self.backup:self.shield=ReturnShield(self)
        return obs,info
class ReturnNativeEnv(ConflictNativeEnv):
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options)
        if self.backup:self.shield=ReturnShield(self)
        return obs,info
