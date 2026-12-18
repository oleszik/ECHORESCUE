"""Version 4 connected-layout generalization. Witnesses are evaluator-only."""
import numpy as np
from .detour_scenes import Scene,DetourEnv
from .geometry import room_boxes,swept_collision
from .mapping import VoxelPlanner

FAMILIES=('connected_rooms','corridor','nested_deadend','vertical_gates','offset_rooms')

def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    r=np.random.default_rng(seed);z=r.uniform(1.4,2.5)
    start=np.array([1.1,5.,z]);goal=np.array([8.9,5.,r.uniform(1.4,2.5)])
    blocks=[];w=[start]
    def box(lo,hi):blocks.append([lo,hi])
    def door(x,y,width=2.8):
        box([x,0,0],[x+.3,y-width/2,4]);box([x,y+width/2,0],[x+.3,10,4])
    if family in ('connected_rooms','offset_rooms'):
        ys=[r.uniform(2.5,2.9),r.uniform(7.1,7.5)]
        if family=='offset_rooms':ys.reverse()
        for x,y in zip((3.1,6.6),ys):
            door(x,y);w.extend([[x-.9,y,z],[x+1.2,y,z]])
    elif family=='corridor':
        box([0,0,0],[10,2.2,4]);box([0,7.8,0],[10,10,4])
        box([3.1,2.2,0],[3.45,5.2,4]);box([6.4,4.8,0],[6.75,7.8,4])
        w.extend([[2.1,6.5,z],[4.5,6.5,z],[5.4,3.5,z],[7.7,3.5,z]])
    elif family=='nested_deadend':
        start=np.array([4.5,5.,z]);goal=np.array([8.9,5.,r.uniform(1.4,2.5)])
        box([6.,3.,0],[6.35,7.,4]);box([2.2,3.,0],[6.35,3.35,4]);box([2.2,6.65,0],[6.35,7.,4])
        box([7.2,0,0],[7.55,6.6,4])
        w=[start,[1.2,5.,z],[1.2,8.1,z],[8.8,8.1,z]]
    elif family=='vertical_gates':
        start[2]=1.;goal[2]=1.
        h=r.uniform(1.2,1.4);ceiling=r.uniform(2.6,2.8)
        box([3.1,0,0],[3.45,10,h]);box([6.5,0,ceiling],[6.85,10,4])
        w.extend([[2.,5.,2.6],[4.5,5.,2.6],[5.4,5.,1.2],[7.9,5.,1.2]])
    w.append(goal);w=np.asarray(w,float);blocks=np.asarray(blocks,float)
    # Rotate the entire mission by a random quarter turn; boxes stay axis aligned.
    k=int(r.integers(4));angle=k*np.pi/2;c,s=np.cos(angle),np.sin(angle)
    R=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def rotate(p):return (np.asarray(p)-[5,5,0])@R.T+[5,5,0]
    start,goal,w=rotate(start),rotate(goal),rotate(w)
    corners=np.array([[x,y,z] for x in (0,1) for y in (0,1) for z in (0,1)])
    rotated=[]
    for lo,hi in blocks:
        pts=rotate(lo+corners*(hi-lo));rotated.append([pts.min(0),pts.max(0)])
    boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),rotated))
    if any(swept_collision(a,b,boxes,.5) for a,b in zip(w,w[1:])):raise ValueError((family,seed,'invalid witness'))
    if not swept_collision(start,goal,boxes):raise ValueError((family,seed,'unblocked'))
    return Scene(family,int(seed),start,goal,boxes,w)

class GeneralizationEnv(DetourEnv):
    """World-frame CPU control with bounded noisy LiDAR and scan loss.

    Orientation dynamics and pose errors are deliberately outside this adapter.
    No simulator boxes are exposed to the planner or safety shield.
    """
    def __init__(self,family='connected_rooms',uncertainty=True,planned=False):
        super().__init__(family);self.max_steps=1000;self.uncertainty=uncertainty;self.planned=planned
    def _observe(self):
        obs=super()._observe()
        if getattr(self,'uncertainty',False):
            self.dense_ranges=np.clip(self.dense_ranges+self.dense_rng.normal(0,.025,len(self.dense_ranges)),0,10)
            self.dense_ranges[self.dense_rng.random(len(self.dense_ranges))<.04]=10
        return obs
    def reset(self,*,seed=None,options=None):
        # DetourEnv's reset hard-codes its v3 factory; replace scene after base reset.
        from .selected_search import DenseSafetyEnv
        DenseSafetyEnv.reset(self,seed=seed)
        if self.planned:self.family=FAMILIES[min(4,self.training_steps//2048)]
        scene_seed=int(seed) if seed is not None else int(self.np_random.integers(0,2**31))
        self.scene=make_scene(self.family,scene_seed);self.pos=self.scene.start.copy();self.goal=self.scene.goal.copy();self.boxes=self.scene.boxes.copy()
        self.wind=self.np_random.normal(0,.02,3);self.path=[self.pos.copy()];self.planner=VoxelPlanner()
        obs=self._observe()
        return self._planned(obs) if self.planned else obs,self._info()
    def _planned(self,obs):
        self.waypoint=self.planner.waypoint(self.pos,self.goal,self.dense_rays,self.dense_ranges)
        obs=obs.copy();obs[:3]=np.clip((self.waypoint-self.pos)/10,-1,1);return obs
    def step(self,action):
        if self.planned:target=self.waypoint.copy();before=np.linalg.norm(target-self.pos)
        obs,reward,term,trunc,info=super().step(action)
        if self.planned:
            reward=3*(before-np.linalg.norm(target-self.pos))-.01+15*info['success']-15*info['collision'];obs=self._planned(obs)
        info['family']=self.family
        return obs,float(reward),term,trunc,info
