"""V7 evaluator/world-only schedules and physical occlusion geometry."""
from dataclasses import dataclass
import numpy as np
from .dynamic_scenes import Mover,DynamicScene,moving_collision
from .geometry import room_boxes,raycast,swept_collision

FAMILIES=('stop_start','occluded_crossing','occluded_stop_start')
@dataclass
class ScheduledMover:
    times:np.ndarray
    points:np.ndarray
    half:np.ndarray
    dwells:list
    def _segment(self,t):
        i=int(np.clip(np.searchsorted(self.times,t,side='right')-1,0,len(self.times)-2));d=self.times[i+1]-self.times[i];s=float(np.clip((t-self.times[i])/d,0,1));return i,d,s
    def position(self,t):
        i,d,s=self._segment(t);return self.points[i]+(self.points[i+1]-self.points[i])*(s*s*(3-2*s))
    def velocity(self,t):
        i,d,s=self._segment(t);return (self.points[i+1]-self.points[i])*6*s*(1-s)/d
    def box(self,t):
        p=self.position(t);return np.array([p-self.half,p+self.half])
    def serial(self):return dict(kind='scheduled',times=self.times.tolist(),points=self.points.tolist(),half=self.half.tolist(),dwells=self.dwells)
    @classmethod
    def from_dict(cls,d):return cls(np.array(d['times']),np.array(d['points']),np.array(d['half']),d['dwells'])

def actor_from_dict(d):return ScheduledMover.from_dict(d) if d.get('kind')=='scheduled' else Mover.from_dict(d)

@dataclass
class StressScene(DynamicScene):
    def serial(self):
        d=super().serial();d.update(profile='stop-start-occlusion-v7',difficulty=FAMILIES.index(self.family));return d

def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    r=np.random.default_rng(seed);start=np.array([1.2,5.,r.uniform(1.6,2.3)]);goal=np.array([8.8,5.,r.uniform(1.6,2.3)]);half=np.array([.4,.4,1.65])
    boxes=[] if family=='stop_start' else [[[3.7,.5,0],[4.0,4.3,4.]]]
    if family=='occluded_crossing':
        omega=r.uniform(.22,.26);actors=[Mover(np.array([5.4,5.,2.]),np.array([0.,2.1,0.]),half,omega,-omega*5.6)]
    else:
        times=[0.];points=[np.array([5.4,3.3,2.])];dwells=[]
        def move(y,speed):
            end=np.array([5.4,y,2.]);duration=1.5*np.linalg.norm(end-points[-1])/speed
            times.append(times[-1]+duration);points.append(end)
        def dwell(duration):
            t=times[-1];times.append(t+duration);points.append(points[-1].copy());dwells.append([t,t+duration])
        move(4.1,r.uniform(.47,.52));dwell(r.uniform(.8,1.2));move(6.9,r.uniform(.47,.52));dwell(r.uniform(.8,2.8))
        direction=-1
        while times[-1]<150:
            move(r.uniform(2.1,3.3) if direction<0 else r.uniform(6.7,7.9),r.uniform(.3,.55));dwell(r.uniform(.7,3.2));direction*=-1
        actors=[ScheduledMover(np.array(times),np.array(points),half,dwells)]
    k=int(r.integers(4));c,s=np.cos(k*np.pi/2),np.sin(k*np.pi/2);R=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    def rotate(p):return (np.asarray(p)-[5,5,0])@R.T+[5,5,0]
    rotated=[]
    for lo,hi in np.array(boxes).reshape(-1,2,3):
        p=rotate([lo,hi]);rotated.append([p.min(0),p.max(0)])
    for m in actors:
        if isinstance(m,ScheduledMover):m.points=rotate(m.points)
        else:m.centre=rotate(m.centre);m.amplitude=R@m.amplitude
        m.half=np.abs(R)@m.half
    static=np.concatenate((room_boxes(np.array([10.,10.,4.])),np.array(rotated).reshape(-1,2,3)))
    return StressScene(family,int(seed),rotate(start),rotate(goal),static,actors,float(r.uniform(-np.pi,np.pi)))

def visibility_fraction(position,box,static):
    # Evaluation only: sample the nearest face, test physical line of sight.
    position=np.asarray(position);centre=box.mean(0);axis=int(np.argmax(np.abs(position[:2]-centre[:2])));other=1-axis
    fixed=box[0,axis] if position[axis]<centre[axis] else box[1,axis]
    points=np.array([[fixed,y,z] if axis==0 else [y,fixed,z] for y in np.linspace(box[0,other]+.02,box[1,other]-.02,5) for z in np.linspace(.8,3.2,5)])
    delta=points-position;distance=np.linalg.norm(delta,axis=1);hit=raycast(position,delta/distance[:,None],static)
    return float(np.mean(hit>=distance-.04))

class ScenarioMetrics:
    """Truth-based audit; never supplied to policy, map or safety."""
    def __init__(self,scene):
        self.scene=scene;self.initial_visibility=visibility_fraction(scene.start,scene.movers[0].box(0),scene.boxes);self.minimum_visibility=self.initial_visibility;self.maximum_visibility=self.initial_visibility
        self.hidden_steps=0;self.actual_stop_samples=0;self.actual_restart_samples=0;self.first_restart=scene.movers[0].dwells[0][1] if isinstance(scene.movers[0],ScheduledMover) else None
    def update(self,position,actor_position,actor_velocity,t):
        m=self.scene.movers[0];v=visibility_fraction(position,np.array([actor_position-m.half,actor_position+m.half]),self.scene.boxes)
        self.minimum_visibility=min(self.minimum_visibility,v);self.maximum_visibility=max(self.maximum_visibility,v);self.hidden_steps+=int(v<.5)
        if isinstance(m,ScheduledMover):
            self.actual_stop_samples+=int(any(a+.1<=t<=b-.1 for a,b in m.dwells) and np.linalg.norm(actor_velocity)<.05)
            self.actual_restart_samples+=int(self.first_restart+.2<t<self.first_restart+4 and np.linalg.norm(actor_velocity)>.15)
    def serial(self):return dict(initial_actor_visibility=self.initial_visibility,minimum_actor_visibility=self.minimum_visibility,maximum_actor_visibility=self.maximum_visibility,occluded_steps=self.hidden_steps,actual_stop_samples=self.actual_stop_samples,actual_restart_samples=self.actual_restart_samples)
