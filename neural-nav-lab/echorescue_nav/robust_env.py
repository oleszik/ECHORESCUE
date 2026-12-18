"""V5 CPU surrogate: random sensor heading, drifted localization, delayed scans."""
import numpy as np
from .generalization import GeneralizationEnv,FAMILIES,make_scene
from .geometry import directions,raycast
from .robust_sensing import SensorPipeline,yaw_rotation,observation,RobustShield,RegisteredPlanner

class RobustEnv(GeneralizationEnv):
    def __init__(self,family='connected_rooms',planned=False,stage=3):
        super().__init__(family,uncertainty=False,planned=False);self.train_planned=planned;self.fault_stage=stage;self.ready=False
        self.body_rays=np.vstack((directions(32,7),[[0,0,1],[0,0,-1]]));self.shield=RobustShield(self)
    def _observe(self):
        if not self.ready:return super()._observe()
        stamp=self.steps*self.dt;self.estimated_pos=self.pipeline.estimate(self.pos,stamp)
        ranges=raycast(self.pos,self.body_rays@self.rotation.T,self.boxes)
        self.frame=self.pipeline.scan(stamp,self.estimated_pos,self.body_rays,ranges,self.rotation,np.zeros(3))
        self.sensor_age=max(0.,stamp-self.frame.stamp)
        self.dense_rays=self.frame.rays;self.dense_ranges=self.frame.ranges
        return observation(self.estimated_pos,self.goal,self.velocity,self.accel,self.frame)
    def reset(self,*,seed=None,options=None):
        self.ready=False;obs,info=super().reset(seed=seed,options=options)
        if self.train_planned:
            self.family=FAMILIES[(self.training_steps//1024)%len(FAMILIES)]
            self.scene=make_scene(self.family,int(self.np_random.integers(0,2**31)))
            self.pos=self.scene.start.copy();self.goal=self.scene.goal.copy();self.boxes=self.scene.boxes.copy();self.path=[self.pos.copy()]
        effective_stage=min(3,1+self.training_steps//4096) if self.train_planned else self.fault_stage
        fault_seed=int(seed) if seed is not None else int(self.np_random.integers(0,2**31))
        self.pipeline=SensorPipeline(fault_seed,effective_stage);self.yaw=float(self.np_random.uniform(-np.pi,np.pi)) if effective_stage>=1 else 0.
        self.rotation=yaw_rotation(self.yaw);self.planner=RegisteredPlanner();self.ready=True
        obs=self._observe()
        return self._planned(obs) if self.train_planned else obs,self._info()
    def _planned(self,obs):
        self.planner.frame=self.frame
        self.waypoint=self.planner.waypoint(self.estimated_pos,self.goal,self.frame.rays,self.frame.ranges)
        obs=obs.copy();obs[:3]=np.clip((self.waypoint-self.estimated_pos)/10,-1,1);return obs
    def step(self,action):
        if self.train_planned:target=self.waypoint.copy();before=np.linalg.norm(target-self.estimated_pos)
        obs,reward,term,trunc,info=super().step(action)
        if self.train_planned:
            reward=3*(before-np.linalg.norm(target-self.estimated_pos))-.01+15*info['success']-15*info['collision'];obs=self._planned(obs)
        info.update(yaw=self.yaw,sensor_age=self.sensor_age,pose_error=float(np.linalg.norm(self.pos-self.estimated_pos)))
        return obs,float(reward),term,trunc,info
