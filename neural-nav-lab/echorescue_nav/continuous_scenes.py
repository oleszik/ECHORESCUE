"""V9 evaluator/world-only scenes. No hover timer or actor truth enters control."""
from dataclasses import dataclass
import numpy as np
from .dynamic_scenes import DynamicScene
from .stress_scenes import ScheduledMover,visibility_fraction
from .reveal_scenes import RevealMetrics
from .geometry import room_boxes
FAMILIES=('continuous_reocclusion','abrupt_reversal','occluded_reversal')
@dataclass
class VelocityActor:
    times:np.ndarray
    velocities:np.ndarray
    start:np.ndarray
    half:np.ndarray
    reversal_times:list
    def __post_init__(self):
        dt=np.diff(self.times);self.points=np.vstack((self.start,self.start+np.cumsum(.5*(self.velocities[:-1]+self.velocities[1:])*dt[:,None],axis=0)))
    def _segment(self,t):
        i=int(np.clip(np.searchsorted(self.times,t,side='right')-1,0,len(self.times)-2));return i,float(np.clip(t-self.times[i],0,self.times[i+1]-self.times[i]))
    def position(self,t):
        i,u=self._segment(t);return self.points[i]+self.velocities[i]*u+.5*(self.velocities[i+1]-self.velocities[i])*u*u/(self.times[i+1]-self.times[i])
    def velocity(self,t):
        i,u=self._segment(t);return self.velocities[i]+(self.velocities[i+1]-self.velocities[i])*u/(self.times[i+1]-self.times[i])
    def box(self,t):
        p=self.position(t);return np.array([p-self.half,p+self.half])
    def serial(self):return dict(kind='velocity_schedule',times=self.times.tolist(),velocities=self.velocities.tolist(),start=self.start.tolist(),half=self.half.tolist(),reversal_times=self.reversal_times)
    @classmethod
    def from_dict(cls,d):return cls(np.array(d['times']),np.array(d['velocities']),np.array(d['start']),np.array(d['half']),d['reversal_times'])

def actor_from_dict(d):return VelocityActor.from_dict(d) if d.get('kind')=='velocity_schedule' else ScheduledMover.from_dict(d)
@dataclass
class ContinuousScene(DynamicScene):
    def serial(self):
        d=super().serial();d.update(profile='continuous-reversal-v9',difficulty=FAMILIES.index(self.family),survey_hold_s=0.);return d

def reversing_actor(x,initial_y,speed,first_turn,half):
    # Ramp +v to -v in 0.2 s, then traverse back and forth; no pose jumps.
    times=[0.,.2,first_turn-.1,first_turn+.1];ys=[0.,speed,speed,-speed];turns=[first_turn]
    y=initial_y+speed*(first_turn-.2)
    direction=-1
    while times[-1]<150:
        target=2.8 if direction<0 else 7.2;duration=abs(target-y)/speed
        times.extend([times[-1]+duration,times[-1]+duration+.2]);ys.extend([direction*speed,-direction*speed]);turns.append(times[-1]-.1)
        y=target;direction*=-1
    return VelocityActor(np.array(times),np.array([[0.,v,0.] for v in ys]),np.array([x,initial_y,2.]),half,turns)

def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    r=np.random.default_rng(seed);start=np.array([1.2,5.,r.uniform(1.6,2.3)]);goal=np.array([8.8,5.,r.uniform(1.6,2.3)])
    boxes=[]
    if family=='abrupt_reversal':
        x=r.uniform(5.1,5.8);speed=r.uniform(.48,.55);intercept=(x-start[0])/.75
        # First inbound crossing conflicts with the nominal drone; rapid reversal
        # follows within the encounter, rather than at a distant path endpoint.
        initial=5.-speed*(intercept-.1);m=reversing_actor(x,initial,speed,intercept+r.uniform(.45,.75),np.array([.4,.55,1.65]))
    else:
        x=r.uniform(7.35,7.65);half=np.array([.4,.7,1.65]);high=5.2;low=3.6;speed=r.uniform(.53,.55);duration=1.5*(high-low)/speed
        intercept=(x-start[0])/.75
        # Immediate slow departure remains visible long enough for scan tracking.
        # A far screen hides the body while the drone travels toward it.
        restart=intercept-.78*duration
        times=[0.,duration,restart,restart+duration];points=[np.array([x,high,2.]),np.array([x,low,2.]),np.array([x,low,2.]),np.array([x,high,2.])]
        if restart<duration:raise ValueError('Invalid continuous schedule')
        if family=='continuous_reocclusion':
            direction=1
            while times[-1]<150:
                y=r.uniform(6.6,7.4) if direction>0 else r.uniform(2.6,3.4);p=np.array([x,y,2.]);times.append(times[-1]+1.5*np.linalg.norm(p-points[-1])/r.uniform(.4,.55));points.append(p);direction*=-1
            m=ScheduledMover(np.array(times),np.array(points),half,[[duration,restart]])
        else:
            # Integrate a bounded velocity trajectory: departure downward,
            # reversal behind the screen, then a rapid reversal after emergence.
            # Choose the hidden dwell so the inbound crossing occurs at intercept.
            down=(high-low)/speed+.2;up_to_cross=(5.-low)/speed+.1;wait=intercept-down-up_to_cross
            ts=[0.,.2,down-.2,down,down+wait,down+wait+.2,intercept+.55,intercept+.75]
            vs=[0.,-speed,-speed,0.,0.,speed,speed,-speed]
            y=5.+speed*.55;direction=-1;turns=[intercept+.65]
            while ts[-1]<150:
                target=2.8 if direction<0 else 7.2;dt=abs(target-y)/speed;ts.extend([ts[-1]+dt,ts[-1]+dt+.2]);vs.extend([direction*speed,-direction*speed]);turns.append(ts[-1]-.1);y=target;direction*=-1
            m=VelocityActor(np.array(ts),np.array([[0,v,0] for v in vs]),np.array([x,high,2.]),half,turns)
        sx=x-half[0]-r.uniform(1.05,1.2)-.22
        boxes=[[[sx,r.uniform(.3,.7),0.],[sx+.22,r.uniform(4.52,4.60),4.]]]
    k=int(r.integers(4));c,s=np.cos(k*np.pi/2),np.sin(k*np.pi/2);R=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    def rotate(p):return (np.asarray(p)-[5,5,0])@R.T+[5,5,0]
    rotated=[]
    for b in boxes:
        p=rotate(b);rotated.append([p.min(0),p.max(0)])
    if isinstance(m,VelocityActor):m.start=rotate(m.start);m.velocities=m.velocities@R.T;m.__post_init__()
    else:m.points=rotate(m.points)
    m.half=np.abs(R)@m.half;static=np.concatenate((room_boxes(np.array([10.,10.,4.])),np.array(rotated).reshape(-1,2,3)))
    return ContinuousScene(family,int(seed),rotate(start),rotate(goal),static,[m],float(r.uniform(-np.pi,np.pi)))

class ContinuousMetrics:
    """Read-only visibility, actual drone displacement and rapid-turn evidence."""
    def __init__(self,scene,position=None):
        self.scene=scene
        # Reuse V8 visibility/track definitions, with no survey control path.
        from types import SimpleNamespace
        proxy=SimpleNamespace(start=scene.start,movers=scene.movers,boxes=scene.boxes,survey_hold_s=0.,reference_reveal_distance_m=0.)
        self.base=RevealMetrics(proxy,position);self.last_pos=np.array(scene.start if position is None else position);self.gap_start=None;self.gap_path=0.;self.max_gap_path=0.;self.max_gap_displacement=0.;self.reversals=0;self.last_v=None;self.last_v_t=0.;self.max_turn_time=0.;self.min_encounter_turn_distance=np.inf
    def update(self,position,actor_position,velocity,t,tracker):
        before=self.base.completed_gaps;old_hidden=self.base.hidden_since;self.base.update(position,actor_position,velocity,t,tracker)
        if old_hidden is None and self.base.hidden_since is not None:self.gap_start=np.array(position);self.gap_path=0.
        if self.gap_start is not None:
            self.gap_path+=float(np.linalg.norm(position-self.last_pos))
            if self.base.completed_gaps>before:
                self.max_gap_path=max(self.max_gap_path,self.gap_path);self.max_gap_displacement=max(self.max_gap_displacement,float(np.linalg.norm(position-self.gap_start)));self.gap_start=None
        v=np.asarray(velocity);speed=np.linalg.norm(v)
        if speed>=.25:
            if self.last_v is not None and np.dot(v,self.last_v)<0 and t-self.last_v_t<=.65:
                self.reversals+=1;self.max_turn_time=max(self.max_turn_time,t-self.last_v_t);self.min_encounter_turn_distance=min(self.min_encounter_turn_distance,float(np.linalg.norm(position-actor_position)))
            self.last_v=v.copy();self.last_v_t=t
        self.last_pos=np.array(position)
    def serial(self):return dict(**self.base.serial(),gap_drone_path_m=self.max_gap_path,gap_drone_displacement_m=self.max_gap_displacement,actual_rapid_reversals=self.reversals,max_actual_reversal_s=self.max_turn_time,min_reversal_drone_distance_m=None if not np.isfinite(self.min_encounter_turn_distance) else self.min_encounter_turn_distance)
