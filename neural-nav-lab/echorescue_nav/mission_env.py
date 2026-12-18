"""V15 CPU profile factory with measured LiDAR and independent acoustic sensing."""
import numpy as np
from .geometry import directions
from .robust_env import RobustEnv
from .dynamic_measured import MeasuredEnv
from .stress_env import StressEnv
from .reveal_env import RevealEnv
from .continuous_env import ContinuousEnv
from .conflict_env import ConflictEnv
from .conflict_sensing import EchoSensor
from .mission_safety import MissionShield
from .generalization import FAMILIES as STATIC
from .dynamic_scenes import FAMILIES as DYNAMIC
from .stress_scenes import FAMILIES as STRESS
from .reveal_scenes import FAMILIES as REVEAL
from .continuous_scenes import FAMILIES as CONTINUOUS
from .conflict_scenes import FAMILIES as NEAR
PROFILES={'static':(RobustEnv,STATIC,20),'v6':(MeasuredEnv,DYNAMIC,25),'v7':(StressEnv,STRESS,30),'v8':(RevealEnv,REVEAL,30),'v9':(ContinuousEnv,CONTINUOUS,30),'near':(ConflictEnv,NEAR,30)}
def make_env(profile,family):
    base,families,_=PROFILES[profile]
    if family not in families:raise ValueError(family)
    class WithMission(base):
        def __init__(self):
            self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf
            if profile=='near':super().__init__(family,True)
            else:super().__init__(family)
            self.body_rays=np.vstack((directions(64,13),[[0,0,1],[0,0,-1]]))
        def _observe(self):
            obs=super()._observe()
            if self.echo_sensor is not None:
                stamp=self.steps*self.dt;self.echo_frame=self.echo_sensor.measure(stamp,self.pos,self.estimated_pos,self.rotation,self.boxes);self.echo_age=stamp-self.echo_frame.stamp
            return obs
        def reset(self,*,seed=None,options=None):
            self.echo_sensor=None;obs,info=super().reset(seed=seed,options=options);self.echo_sensor=EchoSensor(int(seed or 0));self.shield=MissionShield(self);return self._observe(),info
    return WithMission()
