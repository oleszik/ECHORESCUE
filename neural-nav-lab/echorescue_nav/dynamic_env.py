"""CPU dynamic-world surrogate with relative swept collision checks."""
import numpy as np
from .robust_env import RobustEnv
from .robust_sensing import SensorPipeline,yaw_rotation
from .dynamic_scenes import make_scene,FAMILIES,moving_collision,box_distance
from .dynamic_sensing import DynamicShield
from .dynamic_structure import StructuralTemporalPlanner as TemporalPlanner

class DynamicEnv(RobustEnv):
    def __init__(self,family='crossing',planned=False,stage=3):
        super().__init__('connected_rooms',planned=False,stage=stage)
        self.dynamic_family=family;self.dynamic_training=planned;self.dynamic_ready=False;self.max_steps=1200;self.shield=DynamicShield(self)
    def _observe(self):
        if self.dynamic_ready:
            self.boxes=np.concatenate((self.dynamic_scene.boxes,[m.box(self.steps*self.dt) for m in self.dynamic_scene.movers]))
        return super()._observe()
    def reset(self,*,seed=None,options=None):
        self.dynamic_ready=False;self.ready=False;self.family='connected_rooms';super().reset(seed=seed,options=options)
        if self.dynamic_training:self.dynamic_family=FAMILIES[(self.training_steps//1024)%len(FAMILIES)]
        s=int(seed) if seed is not None else int(self.np_random.integers(0,2**31))
        self.dynamic_scene=make_scene(self.dynamic_family,s);self.scene=self.dynamic_scene;self.family=self.dynamic_family
        self.pos=self.scene.start.copy();self.goal=self.scene.goal.copy();self.velocity=np.zeros(3);self.accel=np.zeros(3);self.path=[self.pos.copy()]
        self.pipeline=SensorPipeline(s,3);self.yaw=self.scene.yaw;self.rotation=yaw_rotation(self.yaw);self.planner=TemporalPlanner();self.shield=DynamicShield(self)
        self.dynamic_ready=True;self.min_dynamic_clearance=np.inf;self.encounter_steps=0
        obs=self._observe()
        return self._planned(obs) if self.dynamic_training else obs,self._info()
    def step(self,action):
        old=self.pos.copy();t0=self.steps*self.dt
        if self.dynamic_training:target=self.waypoint.copy();before=np.linalg.norm(target-self.estimated_pos)
        # Point-mass speed matches the native half-speed follower.
        command=np.asarray(action)*.5;delta=self.goal-self.estimated_pos
        if np.linalg.norm(delta)<1.:command=np.clip(.8*delta-.2*self.velocity,-.5,.5)
        # Collision evaluator uses static geometry here; dynamic relative sweeps
        # are evaluated separately after the actual vehicle integration.
        self.boxes=self.dynamic_scene.boxes
        obs,reward,term,trunc,info=super().step(command)
        hit=moving_collision(old,self.pos,self.dynamic_scene.movers,t0,self.steps*self.dt)
        if hit:info['collision']=True;info['success']=False;term=True;trunc=False;self.closed=True
        distances=[box_distance(self.pos,m.box(self.steps*self.dt))-.22 for m in self.dynamic_scene.movers]
        self.min_dynamic_clearance=min(self.min_dynamic_clearance,min(distances));self.encounter_steps+=int(min(distances)<2.)
        if self.dynamic_training:
            reward=3*(before-np.linalg.norm(target-self.estimated_pos))-.01+15*info['success']-15*info['collision'];obs=self._planned(obs)
        info.update(min_dynamic_clearance=float(self.min_dynamic_clearance),encounter_steps=self.encounter_steps,brakes=getattr(self.shield,'brakes',0),avoidances=getattr(self.shield,'escapes',0),unavoidable=getattr(self.shield,'unavoidable',0))
        return obs,float(reward),term,trunc,info
