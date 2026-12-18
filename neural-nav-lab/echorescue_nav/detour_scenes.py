"""Blocked-but-reachable scene families. Witness routes are evaluator-only."""
from dataclasses import dataclass
import numpy as np
from .geometry import room_boxes,swept_collision
from .selected_search import DenseSafetyEnv

FAMILIES=('open','blocks','barrier','doorway','u_trap')

@dataclass
class Scene:
    family:str
    seed:int
    start:np.ndarray
    goal:np.ndarray
    boxes:np.ndarray
    witness:np.ndarray
    def serial(self):
        return dict(family=self.family,seed=self.seed,start=self.start.tolist(),goal=self.goal.tolist(),boxes=self.boxes.tolist(),witness=self.witness.tolist(),direct_blocked=bool(swept_collision(self.start,self.goal,self.boxes)))


def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    r=np.random.default_rng(seed)
    z=r.uniform(1.3,2.6);cy=r.uniform(4.7,5.3)
    start=np.array([1.1,cy,z]);goal=np.array([8.8,cy,z])
    blocks=[];witness=[start]
    if family=='blocks':
        half=r.uniform(.55,.85)
        blocks=[[[3.5,cy-half,z-.65],[4.3,cy+half,z+.65]],[[5.5,cy-half,z-.65],[6.3,cy+half,z+.65]]]
        witness.extend([[2.6,cy-1.65,z],[7.1,cy-1.65,z]])
    elif family=='barrier':
        half=r.uniform(1.3,2.0);x=r.uniform(4.3,4.8)
        blocks=[[[x,cy-half,0],[x+.45,cy+half,4]]]
        witness.extend([[x-1.,cy-half-1.1,z],[x+1.5,cy-half-1.1,z]])
    elif family=='doorway':
        x=r.uniform(4.2,4.8);door=r.uniform(7.2,7.6);width=r.uniform(2.2,2.5)
        low,high=door-width/2,door+width/2
        blocks=[[[x,0,0],[x+.45,low,4]],[[x,high,0],[x+.45,10,4]]]
        witness.extend([[x-1.,door,z],[x+1.5,door,z]])
    elif family=='u_trap':
        left=r.uniform(2.0,2.3);right=r.uniform(6.0,6.3);low=r.uniform(3.0,3.2);high=r.uniform(6.8,7.0)
        start=np.array([4.5,(low+high)/2,z]);goal=np.array([8.8,(low+high)/2,z])
        blocks=[[[right,low,0],[right+.35,high,4]],[[left,low,0],[right+.35,low+.35,4]],[[left,high-.35,0],[right+.35,high,4]]]
        witness=[start,[left-1.,start[1],z],[left-1.,high+1.05,z],[right+1.4,high+1.05,z]]
    witness.append(goal)
    boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),np.array(blocks).reshape(-1,2,3)))
    witness=np.asarray(witness)
    if any(swept_collision(a,b,boxes,.5) for a,b in zip(witness,witness[1:])):
        raise ValueError('Invalid evaluator witness')
    if family!='open' and not swept_collision(start,goal,boxes):raise ValueError('Route not obstructed')
    return Scene(family,int(seed),start,goal,boxes,witness)


class DetourEnv(DenseSafetyEnv):
    def __init__(self,family='barrier',**kwargs):
        super().__init__(sensors='lidar',difficulty=0,clearance=.6,**kwargs)
        self.family=family;self.max_steps=600
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        scene_seed=int(seed) if seed is not None else int(self.np_random.integers(0,2**31))
        self.scene=make_scene(self.family,scene_seed)
        self.pos=self.scene.start.copy();self.goal=self.scene.goal.copy();self.boxes=self.scene.boxes.copy()
        self.wind=self.np_random.normal(0,.015,3)
        self.path=[self.pos.copy()]
        return self._observe(),self._info()


class LocalWaypointEnv(DenseSafetyEnv):
    """All-heading local-goal training; the policy never receives obstacle boxes."""
    def __init__(self):
        super().__init__(sensors='lidar',difficulty=0,clearance=.6)
        self.max_steps=140
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        self.pos=self.np_random.uniform([1.,1.,1.],[9.,9.,3.])
        for _ in range(100):
            target=np.clip(self.pos+self.np_random.uniform([-3.5,-3.5,-1.],[3.5,3.5,1.]),[.9,.9,.9],[9.1,9.1,3.1])
            if np.linalg.norm(target-self.pos)>1.:break
        self.goal=target;self.path=[self.pos.copy()]
        # Stage 0 is empty; later stages add small clutter away from endpoints.
        obstacles=[]
        count=min(3,self.training_steps//4000)
        for _ in range(count):
            c=self.np_random.uniform([2.,2.,1.],[8.,8.,3.]);h=np.full(3,.3)
            if all(np.linalg.norm(c-p)>1.1 for p in (self.pos,self.goal)):obstacles.append([c-h,c+h])
        self.boxes=np.concatenate((room_boxes(self.size),np.asarray(obstacles).reshape(-1,2,3)))
        return self._observe(),self._info()


class PlannedDetourTrainingEnv(DetourEnv):
    """PPO learns local tracking on progressively harder sensor-planned routes."""
    def __init__(self):
        super().__init__('blocks')
        self.waypoint=None
    def _planned_observation(self,obs):
        self.waypoint=self.planner.waypoint(self.pos,self.goal,self.dense_rays,self.dense_ranges)
        obs=obs.copy();obs[:3]=np.clip((self.waypoint-self.pos)/10,-1,1)
        return obs
    def reset(self,*,seed=None,options=None):
        from .mapping import VoxelPlanner
        self.family=('blocks','barrier','doorway','u_trap')[min(3,self.training_steps//4096)]
        obs,info=super().reset(seed=seed,options=options)
        self.planner=VoxelPlanner()
        return self._planned_observation(obs),info
    def step(self,action):
        target=self.waypoint.copy();before=np.linalg.norm(target-self.pos)
        obs,_,term,trunc,info=super().step(action)
        reward=3*(before-np.linalg.norm(target-self.pos))-.01
        reward+=15*info['success']-15*info['collision']
        info['family']=self.family
        return self._planned_observation(obs),float(reward),term,trunc,info
