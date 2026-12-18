"""V9 continuous navigation; the goal is active from the first step."""
import numpy as np
from .dynamic_env import DynamicEnv
from .dynamic_measured import MeasuredPlanner
from .dynamic_gap_tracking import GapAwareShield
from .robust_sensing import SensorPipeline,yaw_rotation
from .geometry import directions
from .continuous_scenes import make_scene,FAMILIES,ContinuousMetrics
class ContinuousEnv(DynamicEnv):
    def __init__(self,family='continuous_reocclusion',planned=False):super().__init__('crossing',planned=planned);self.reveal_family=family;self.body_rays=np.vstack((directions(64,13),[[0,0,1],[0,0,-1]]))
    @property
    def control_goal(self):return self.goal
    def _planned(self,obs):
        self.planner.frame=self.frame;self.waypoint=self.planner.waypoint(self.estimated_pos,self.control_goal,self.frame.rays,self.frame.ranges);obs=obs.copy();obs[:3]=np.clip((self.waypoint-self.estimated_pos)/10,-1,1);return obs
    def reset(self,*,seed=None,options=None):
        train=self.dynamic_training;self.dynamic_training=False;self.dynamic_family='crossing';super().reset(seed=seed,options=options);self.dynamic_training=train
        seed=int(seed) if seed is not None else int(self.np_random.integers(0,2**31))
        family=self.reveal_family
        if family=='auto':family=FAMILIES[min(2,self.training_steps//2048)] if self.training_steps<6144 else FAMILIES[int(self.np_random.integers(3))]
        self.scene=make_scene(family,seed);self.dynamic_scene=self.scene;self.family=family;self.difficulty=FAMILIES.index(family)
        self.pos=self.scene.start.copy();self.goal=self.scene.goal.copy();self.velocity=np.zeros(3);self.accel=np.zeros(3);self.path=[self.pos.copy()]
        self.pipeline=SensorPipeline(seed,3);self.yaw=self.scene.yaw;self.rotation=yaw_rotation(self.yaw);self.planner=MeasuredPlanner();self.shield=GapAwareShield(self);self.audit=ContinuousMetrics(self.scene);obs=self._observe()
        return (self._planned(obs) if train else obs),dict(self._info(),**self.audit.serial())
    def step(self,action):
        obs,r,t,tr,info=super().step(action);time=self.steps*self.dt;m=self.scene.movers[0];self.audit.update(self.pos,m.position(time),m.velocity(time),time,self.shield.tracker);info.update(self.audit.serial());return obs,r,t,tr,info
