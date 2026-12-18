"""V7 CPU scenes with real ray occlusion and the preserved V6 controller stack."""
import numpy as np
from .dynamic_env import DynamicEnv
from .dynamic_measured import MeasuredPlanner,MeasuredAgent
from .dynamic_gap_tracking import GapAwareShield
from .robust_sensing import SensorPipeline,yaw_rotation
from .stress_scenes import make_scene,FAMILIES,ScenarioMetrics

class StressEnv(DynamicEnv):
    def __init__(self,family='stop_start',planned=False):
        super().__init__('crossing',planned=planned);self.stress_family=family
    def reset(self,*,seed=None,options=None):
        training=self.dynamic_training;self.dynamic_training=False;self.dynamic_family='crossing'
        super().reset(seed=seed,options=options);self.dynamic_training=training
        s=int(seed) if seed is not None else int(self.np_random.integers(0,2**31))
        if self.stress_family=='auto':
            level=min(2,self.training_steps//2048);family=FAMILIES[level] if self.training_steps<6144 else FAMILIES[int(self.np_random.integers(3))]
        else:family=self.stress_family
        self.scene=make_scene(family,s);self.dynamic_scene=self.scene;self.family=family;self.difficulty=FAMILIES.index(family)
        self.pos=self.scene.start.copy();self.goal=self.scene.goal.copy();self.velocity=np.zeros(3);self.accel=np.zeros(3);self.path=[self.pos.copy()]
        self.pipeline=SensorPipeline(s,3);self.yaw=self.scene.yaw;self.rotation=yaw_rotation(self.yaw);self.planner=MeasuredPlanner();self.shield=GapAwareShield(self)
        self.audit=ScenarioMetrics(self.scene);obs=self._observe()
        return (self._planned(obs) if training else obs),dict(self._info(),**self.audit.serial())
    def step(self,action):
        obs,reward,term,trunc,info=super().step(action);t=self.steps*self.dt;m=self.scene.movers[0]
        self.audit.update(self.pos,m.position(t),m.velocity(t),t);info.update(self.audit.serial())
        return obs,reward,term,trunc,info
