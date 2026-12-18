"""V10 world faults and randomized hidden turns; evaluator truth only."""
from dataclasses import dataclass
import numpy as np
from .continuous_scenes import make_scene as previous_scene,VelocityActor,actor_from_dict
from .dynamic_scenes import DynamicScene
from .stress_scenes import visibility_fraction
FAMILIES=('short_outage','long_outage','hidden_turn_outage')
@dataclass
class OutageScene(DynamicScene):
    outages:list
    hidden_turn_time:float
    def serial(self):
        d=super().serial();d.update(profile='outage-recovery-v10',difficulty=FAMILIES.index(self.family),survey_hold_s=0.,outages=self.outages,hidden_turn_time=self.hidden_turn_time);return d

def make_scene(family,seed):
    if family not in FAMILIES:raise ValueError(family)
    s=previous_scene('occluded_reversal',seed);r=np.random.default_rng(seed+1931);begin=float(r.uniform(4.,4.2) if family=='hidden_turn_outage' else r.uniform(5.,5.2));duration=float(r.uniform(1.,1.4) if family=='short_outage' else r.uniform(2.6,3.0));turn=-1.
    if family=='hidden_turn_outage':
        old=s.movers[0];axis=int(np.argmax(np.ptp(old.points[:,:2],axis=0)));direction=-old.velocities[1,axis]/np.linalg.norm(old.velocities[1]);speed=float(r.uniform(.48,.55));down=1.6/speed+.2;resume=float(r.uniform(4.35,4.5));turn=float(r.uniform(5.,5.25))
        ts=[0.,.2,down-.2,down,resume,resume+.2,turn-.1,turn+.1];vs=[0.,-speed,-speed,0.,0.,-speed,-speed,speed]
        low=3.6-speed*(turn-resume-.2);y=low;target=float(r.uniform(5.4,6.1));sign=1
        while ts[-1]<150:
            end=ts[-1]+abs(target-y)/speed;ts.extend([end,end+.2]);vs.extend([sign*speed,-sign*speed]);y=target;sign*=-1;target=2.8 if sign<0 else 7.2
        velocities=np.zeros((len(vs),3));velocities[:,axis]=np.array(vs)*direction
        # Original first downward velocity reveals the quarter-turn orientation.
        m=VelocityActor(np.array(ts),velocities,old.start.copy(),old.half.copy(),[turn]+[ts[i]-.1 for i in range(9,len(ts),2)]);s.movers=[m]
    return OutageScene(family,int(seed),s.start,s.goal,s.boxes,s.movers,s.yaw,[[begin,begin+duration]],turn)

class OutageMetrics:
    """Actual stale control, recovery and blinded hidden-turn audit."""
    def __init__(self,scene):
        self.scene=scene;self.control_stale=0;self.nonzero_stale=0;self.stale_since=None;self.max_stale_s=0.;self.completed_stale=0;self.last_v=None;self.last_t=0.;self.hidden_blind_turns=0;self.max_actor_shift=0.;self.actor_at_drop=None;self.prior_track=False;self.post_track=False;self.post_track_delay=None;self.recovery_delay=0.;self.drop_end=scene.outages[-1][1];self.recovery_release_t=None
    def update(self,position,actor_position,velocity,t,control_age,command,tracker,gate,frame):
        confirmed=any(q.count>=3 and not tracker.is_static(q) and np.linalg.norm(q.centre[:2]-actor_position[:2])<.95 for q in tracker.tracks)
        if t<self.scene.outages[0][0] and confirmed:self.prior_track=True
        if t>self.drop_end and confirmed:
            self.post_track=True
            if self.post_track_delay is None:self.post_track_delay=t-self.drop_end
        stale=control_age>.35
        if stale:
            self.control_stale+=1;self.nonzero_stale+=int(np.linalg.norm(command)>1e-9)
            if self.stale_since is None:self.stale_since=t
        elif self.stale_since is not None:
            self.max_stale_s=max(self.max_stale_s,t-self.stale_since);self.completed_stale+=1;self.stale_since=None
        if any(a<=t<b for a,b in self.scene.outages):
            if self.actor_at_drop is None:self.actor_at_drop=np.array(actor_position)
            self.max_actor_shift=max(self.max_actor_shift,float(np.linalg.norm(actor_position-self.actor_at_drop)))
        v=np.array(velocity)
        if np.linalg.norm(v)>=.25:
            if self.last_v is not None and np.dot(v,self.last_v)<0 and t-self.last_t<=.65 and stale and any(a<=t<b for a,b in self.scene.outages):
                m=self.scene.movers[0];vis=visibility_fraction(position,np.array([actor_position-m.half,actor_position+m.half]),self.scene.boxes)
                if vis<=.25:self.hidden_blind_turns+=1
            self.last_v=v;self.last_t=t
        if t>=self.drop_end and gate is not None and gate.releases and gate.mode in ['ramp','normal'] and self.recovery_release_t is None:
            self.recovery_release_t=t;self.recovery_delay=max(0,t-self.drop_end)
    def serial(self):return dict(outage_windows=self.scene.outages,stale_control_cycles=self.control_stale,nonzero_stale_commands=self.nonzero_stale,completed_stale_intervals=self.completed_stale,max_completed_stale_s=self.max_stale_s,prior_actor_track=self.prior_track,post_outage_actor_track=self.post_track,post_actor_track_delay_s=self.post_track_delay,hidden_blind_turns=self.hidden_blind_turns,actor_shift_during_outage_m=self.max_actor_shift,recovery_release_delay_s=self.recovery_delay,recovery_released=self.recovery_release_t is not None,survey_hold_s=0.)
