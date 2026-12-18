"""V11 evaluator-only near-conflict transport outages; no truth enters control."""
from dataclasses import dataclass
import numpy as np
from .dynamic_scenes import DynamicScene
from .continuous_scenes import VelocityActor,actor_from_dict
from .geometry import room_boxes
FAMILIES=('head_on','crossing_loss','screened_approach')
@dataclass
class ConflictScene(DynamicScene):
    outages:list
    def serial(self):
        d=super().serial();d.update(profile='near-conflict-v11',outages=self.outages,survey_hold_s=0.,difficulty=FAMILIES.index(self.family));return d

def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    r=np.random.default_rng(seed);start=np.array([1.2,5.,r.uniform(1.7,2.2)]);goal=np.array([8.8,5.,r.uniform(1.7,2.2)]);speed=float(r.uniform(.48,.55));half=np.array([.4,.5,1.65]);blocks=[]
    begin=float(r.uniform(2.6,3.0));duration=float(r.uniform(4.8,5.2))
    if family=='crossing_loss':
        x=float(r.uniform(3.5,3.8));p=np.array([x,5.+speed*((x-1.2)/.75-.1),2.]);axis=1;target=2.4
    else:
        p=np.array([r.uniform(7.1,7.4),5.,2.]);axis=0;target=1.4
        if family=='screened_approach':blocks=[[[4.8,1.,0.],[5.05,3.4,4.]]]
    ts=[0.,.2];vs=[0.,-speed];y=p[axis]-.1*speed;sign=-1
    while ts[-1]<150:
        dt=abs(target-y)/speed;ts.extend([ts[-1]+dt,ts[-1]+dt+.2]);vs.extend([sign*speed,-sign*speed]);y=target;sign*=-1;target=(7.6 if axis==1 else 8.) if sign>0 else (2.4 if axis==1 else 1.4)
    vel=np.zeros((len(ts),3));vel[:,axis]=vs;m=VelocityActor(np.array(ts),vel,p,half,[])
    k=int(r.integers(4));a=k*np.pi/2;R=np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1.]])
    def rotate(q):return (np.asarray(q)-[5,5,0])@R.T+[5,5,0]
    m.start=rotate(m.start);m.velocities=m.velocities@R.T;m.half=np.abs(R)@m.half;m.__post_init__();bs=[]
    for b in blocks:
        q=rotate(b);bs.append([q.min(0),q.max(0)])
    boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),np.array(bs).reshape(-1,2,3)))
    return ConflictScene(family,int(seed),rotate(start),rotate(goal),boxes,[m],float(r.uniform(-np.pi,np.pi)),[[begin,begin+duration]])
