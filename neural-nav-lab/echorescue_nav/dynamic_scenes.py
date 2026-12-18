"""Evaluator-only static geometry and continuously moving solid trajectories."""
from dataclasses import dataclass
import numpy as np
from .geometry import room_boxes,swept_collision

FAMILIES=('crossing','approaching','doorway','double_crossing')
@dataclass
class Mover:
    centre:np.ndarray
    amplitude:np.ndarray
    half:np.ndarray
    omega:float
    phase:float
    def position(self,t):return self.centre+self.amplitude*np.sin(self.phase+self.omega*t)
    def velocity(self,t):return self.amplitude*self.omega*np.cos(self.phase+self.omega*t)
    def box(self,t):
        p=self.position(t);return np.array([p-self.half,p+self.half])
    def serial(self):return dict(centre=self.centre.tolist(),amplitude=self.amplitude.tolist(),half=self.half.tolist(),omega=self.omega,phase=self.phase)
    @classmethod
    def from_dict(cls,d):return cls(np.array(d['centre']),np.array(d['amplitude']),np.array(d['half']),d['omega'],d['phase'])
@dataclass
class DynamicScene:
    family:str
    seed:int
    start:np.ndarray
    goal:np.ndarray
    boxes:np.ndarray
    movers:list
    yaw:float
    def serial(self):return dict(family=self.family,seed=self.seed,start=self.start.tolist(),goal=self.goal.tolist(),boxes=self.boxes.tolist(),movers=[x.serial() for x in self.movers],yaw=self.yaw,difficulty=0)

def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    r=np.random.default_rng(seed);start=np.array([1.2,5.,r.uniform(1.6,2.3)]);goal=np.array([8.8,5.,r.uniform(1.6,2.3)])
    omega=r.uniform(.22,.26);half=np.array([.4,.4,1.65]);blocks=[]
    if family=='crossing':movers=[Mover(np.array([4.8,5.,2.]),np.array([0.,2.1,0.]),half,omega,-omega*((4.8-1.2)/.75)+r.uniform(-.08,.08))]
    elif family=='approaching':movers=[Mover(np.array([5.2,5.,2.]),np.array([2.1,0.,0.]),half,omega,r.uniform(1.4,1.7))]
    elif family=='doorway':
        blocks=[[[4.9,0,0],[5.25,3.,4]],[[4.9,7.,0],[5.25,10,4]]]
        movers=[Mover(np.array([5.3,5.,2.]),np.array([2.1,0.,0.]),np.array([.38,.65,1.65]),omega,r.uniform(1.2,1.7))]
    else:movers=[Mover(np.array([x,5.,2.]),np.array([0.,a,0.]),half,omega,r.uniform(-omega*t-.08,-omega*t+.08)) for x,a,t in [(3.7,2.1,(3.7-1.2)/.75),(6.3,-2.1,(6.3-1.2)/.75)]]
    k=int(r.integers(4));c,s=np.cos(k*np.pi/2),np.sin(k*np.pi/2);R=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    def rotate(p):return (np.asarray(p)-[5,5,0])@R.T+[5,5,0]
    start,goal=rotate(start),rotate(goal)
    rotated=[]
    for lo,hi in np.array(blocks).reshape(-1,2,3):
        pts=rotate(np.array([lo,hi]));rotated.append([pts.min(0),pts.max(0)])
    for m in movers:m.centre=rotate(m.centre);m.amplitude=R@m.amplitude;m.half=np.abs(R)@m.half
    boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),np.asarray(rotated).reshape(-1,2,3)))
    for m in movers:
        for t in np.linspace(0,2*np.pi/m.omega,50):
            p=m.position(t)
            if swept_collision(p,p,boxes,float(max(m.half[:2]))):raise ValueError('Moving object intersects static geometry')
    return DynamicScene(family,int(seed),start,goal,boxes,movers,float(r.uniform(-np.pi,np.pi)))

def moving_collision(start,end,movers,t0,t1,radius=.22):
    # Relative sweep catches an obstacle crossing a stationary drone between samples.
    for m in movers:
        if swept_collision(np.asarray(start)-m.position(t0),np.asarray(end)-m.position(t1),np.array([[-m.half,m.half]]),radius):return True
    return False

def box_distance(position,box):
    return float(np.linalg.norm(np.maximum(np.maximum(box[0]-position,position-box[1]),0)))
