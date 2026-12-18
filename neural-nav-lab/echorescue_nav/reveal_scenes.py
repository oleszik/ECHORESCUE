"""V8 world/evaluator scenes: varied reveal geometry and real re-occlusion."""
from dataclasses import dataclass
import numpy as np
from .dynamic_scenes import DynamicScene,Mover,moving_collision
from .stress_scenes import ScheduledMover,visibility_fraction
from .geometry import room_boxes
FAMILIES=('varied_reveal','reoccluded_short','reoccluded_long')
@dataclass
class RevealScene(DynamicScene):
    survey_hold_s:float
    reference_reveal_distance_m:float
    def serial(self):
        d=super().serial();d.update(profile='reveal-reocclusion-v8',difficulty=FAMILIES.index(self.family),survey_hold_s=self.survey_hold_s,reference_reveal_distance_m=self.reference_reveal_distance_m);return d

def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    r=np.random.default_rng(seed);start=np.array([1.2,5.,r.uniform(1.6,2.3)]);goal=np.array([8.8,5.,r.uniform(1.6,2.3)])
    hold=0. if family=='varied_reveal' else (6. if family=='reoccluded_short' else 10.)
    x=r.uniform(5.2,6.1) if not hold else r.uniform(4.4,4.8);half=np.array([.4,.4 if not hold else .7,1.65])
    if not hold:
        omega=r.uniform(.22,.26);m=Mover(np.array([x,5.,2.]),np.array([0.,2.1,0.]),half,omega,-omega*(x-1.2)/.75);hidden=m.position(0)
    else:
        high=5.2;low=3.6;speed=r.uniform(.50,.55);duration=1.5*(high-low)/speed
        times=[0.,1.,1.+duration];points=[np.array([x,high,2.]),np.array([x,high,2.]),np.array([x,low,2.])];dwells=[[0.,1.]]
        intercept=hold+(x-1.2)/.75;restart=intercept-.78*duration
        if restart-times[-1]<.5:raise ValueError('Invalid dwell')
        dwells.append([times[-1],restart]);times.append(restart);points.append(points[-1].copy());times.append(restart+duration);points.append(np.array([x,high,2.]))
        direction=1
        while times[-1]<150:
            wait=r.uniform(.7,2.8);dwells.append([times[-1],times[-1]+wait]);times.append(times[-1]+wait);points.append(points[-1].copy())
            y=r.uniform(6.7,7.9) if direction>0 else r.uniform(2.2,3.3);end=np.array([x,y,2.]);dt=1.5*np.linalg.norm(end-points[-1])/r.uniform(.3,.55);times.append(times[-1]+dt);points.append(end);direction*=-1
        m=ScheduledMover(np.array(times),np.array(points),half,dwells);hidden=np.array([x,low,2.])
    fraction=r.uniform(.55,.78);thickness=r.uniform(.18,.32);sx=min(start[0]+fraction*(x-half[0]-start[0]),x-half[0]-1.0-thickness);fraction=(sx-start[0])/(x-half[0]-start[0])
    top=5.+fraction*(hidden[1]+half[1]-5.)+r.uniform(.13,.23);top=min(top,4.7)
    screen=np.array([[sx,r.uniform(.2,.8),0.],[sx+thickness,top,4.]])
    k=int(r.integers(4));c,s=np.cos(k*np.pi/2),np.sin(k*np.pi/2);R=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    def rotate(p):return (np.asarray(p)-[5,5,0])@R.T+[5,5,0]
    p=rotate(screen);screen=np.array([p.min(0),p.max(0)]);start,goal,hidden=rotate(start),rotate(goal),rotate(hidden)
    if isinstance(m,ScheduledMover):m.points=rotate(m.points)
    else:m.centre=rotate(m.centre);m.amplitude=R@m.amplitude
    m.half=np.abs(R)@m.half;boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),[screen]))
    reference=0.
    for u in np.linspace(0,1,200):
        p=start+(goal-start)*u
        if visibility_fraction(p,np.array([hidden-m.half,hidden+m.half]),boxes)>=.5:
            reference=float(np.linalg.norm(p-hidden));break
    return RevealScene(family,int(seed),start,goal,boxes,[m],float(r.uniform(-np.pi,np.pi)),hold,reference)

class RevealMetrics:
    """Geometric and tracker audits; no outputs feed control decisions."""
    def __init__(self,scene,position=None):
        self.scene=scene;self.initial_visibility=visibility_fraction(scene.start if position is None else position,scene.movers[0].box(0),scene.boxes)
        self.max_visibility=self.initial_visibility;self.seen=self.initial_visibility>=.5;self.hidden_since=None;self.completed_gaps=0;self.max_gap_s=0.;self.hidden_steps=0;self.confirmed_before_gap=False;self.ever_confirmed=False;self.valid_tracked_gaps=0;self.first_reveal_distance=None;self.hold_error=0.
    def update(self,position,actor_position,actor_velocity,t,tracker):
        m=self.scene.movers[0];v=visibility_fraction(position,np.array([actor_position-m.half,actor_position+m.half]),self.scene.boxes);self.max_visibility=max(self.max_visibility,v);self.hidden_steps+=int(v<=.25)
        confirmed=any(q.count>=3 and not tracker.is_static(q) and np.linalg.norm(q.centre[:2]-actor_position[:2])<.95 for q in tracker.tracks)
        if v>=.5:
            if not self.seen and self.first_reveal_distance is None:self.first_reveal_distance=float(np.linalg.norm(position-actor_position))
            self.seen=True
            if self.hidden_since is not None:
                self.completed_gaps+=1;gap=t-self.hidden_since;self.max_gap_s=max(self.max_gap_s,gap)
                if self.confirmed_before_gap:self.valid_tracked_gaps+=1
                self.hidden_since=None
            if confirmed:self.ever_confirmed=True
        elif self.seen and v<=.25 and self.hidden_since is None:
            self.hidden_since=t;self.confirmed_before_gap=self.ever_confirmed
        if t<=self.scene.survey_hold_s:self.hold_error=max(self.hold_error,float(np.linalg.norm(position-self.scene.start)))
    def serial(self):return dict(initial_actor_visibility=self.initial_visibility,maximum_actor_visibility=self.max_visibility,occluded_steps=self.hidden_steps,completed_reocclusions=self.completed_gaps,max_completed_reocclusion_s=self.max_gap_s,tracked_reocclusions=self.valid_tracked_gaps,tracker_confirmed_before_loss=self.ever_confirmed,first_reveal_distance_m=self.first_reveal_distance,survey_hold_s=self.scene.survey_hold_s,max_survey_hold_error_m=self.hold_error,reference_reveal_distance_m=self.scene.reference_reveal_distance_m)
