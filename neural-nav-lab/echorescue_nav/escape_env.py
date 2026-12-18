"""V13 opt-in CPU and native adapters; unchanged worlds, sensing and policy."""
from .conflict_env import ConflictEnv
from .conflict_native import ConflictNativeEnv
from .escape_safety import EscapeShield
class EscapeEnv(ConflictEnv):
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options)
        if self.backup:self.shield=EscapeShield(self)
        return obs,info
class EscapeNativeEnv(ConflictNativeEnv):
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options)
        if self.backup:self.shield=EscapeShield(self)
        return obs,info
