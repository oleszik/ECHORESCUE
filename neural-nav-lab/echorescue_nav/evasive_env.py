"""V14 opt-in adapters, preserving V11–V13 source and physical worlds."""
from .conflict_env import ConflictEnv
from .conflict_native import ConflictNativeEnv
from .evasive_safety import EvasiveShield
class EvasiveEnv(ConflictEnv):
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options);self.shield=EvasiveShield(self);return obs,info
class EvasiveNativeEnv(ConflictNativeEnv):
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options);self.shield=EvasiveShield(self);return obs,info
