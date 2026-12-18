"""V11 paired CPU tests, same plant/PPO, independent acoustic noise stream."""
import numpy as np
from .outage_env import OutageEnv
from .outage_safety import OutagePipeline,RecoveryShield
from .robust_sensing import SensorPipeline,yaw_rotation
from .dynamic_measured import MeasuredPlanner
from .dynamic_env import DynamicEnv
from .conflict_scenes import make_scene,FAMILIES
from .conflict_sensing import EchoSensor
from .conflict_safety import BackupShield
class ConflictEnv(OutageEnv):
    def __init__(self,family='head_on',backup=False):
        super().__init__('short_outage');self.conflict_family=family;self.backup=backup;self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf
    def reset(self,*,seed=None,options=None):
        self.echo_sensor=None;super().reset(seed=seed,options=options);self.scene=make_scene(self.conflict_family,int(seed));self.dynamic_scene=self.scene;self.family=self.scene.family;self.difficulty=FAMILIES.index(self.family)
        self.pos=self.scene.start.copy();self.goal=self.scene.goal.copy();self.velocity=np.zeros(3);self.accel=np.zeros(3);self.path=[self.pos.copy()]
        self.pipeline=OutagePipeline(SensorPipeline(int(seed),3),self.scene.outages);self.yaw=self.scene.yaw;self.rotation=yaw_rotation(self.yaw);self.planner=MeasuredPlanner();self.shield=BackupShield(self) if self.backup else RecoveryShield(self);self.echo_sensor=EchoSensor(int(seed));obs=self._observe();return obs,self._info()
    def _observe(self):
        obs=super()._observe()
        if self.echo_sensor is not None:
            self.echo_frame=self.echo_sensor.measure(self.steps*self.dt,self.pos,self.estimated_pos,self.rotation,self.boxes);self.echo_age=self.steps*self.dt-self.echo_frame.stamp
        return obs
    def step(self,action):
        obs,r,t,tr,info=DynamicEnv.step(self,action);info.update(backup_cycles=getattr(self.shield,'backup_cycles',0),backup_mode=getattr(self.shield,'backup_mode','hold' if self.sensor_age>.35 else 'lidar'));return obs,r,t,tr,info
