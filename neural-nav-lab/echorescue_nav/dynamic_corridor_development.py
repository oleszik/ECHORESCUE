"""Development-only comfort-margin alignment; actual qualification gates unchanged."""
import numpy as np
from .dynamic_gap_tracking import GapAwareTracker as MotionTracker
from .robust_sensing import valid_frame,MAX_AGE
class CorridorShield:
    """Independent tracker and 1.2 s velocity rollout; never reads the route/map."""
    def __init__(self,env):
        self.env=env;self.tracker=MotionTracker();self.brakes=0;self.escapes=0;self.unavoidable=0;self.last_command=np.zeros(3);self.last_clearance=np.inf
    def filter(self,command,velocity,ranges=None,rays=None,age=0.):
        e=self.env;f=e.frame;v=np.asarray(velocity,float);command=np.asarray(command,float)
        if (not valid_frame(f) or not np.isfinite(e.sensor_age) or e.sensor_age<0 or e.sensor_age>MAX_AGE or not np.all(np.isfinite(e.estimated_pos)) or not np.all(np.isfinite(v)) or not np.all(np.isfinite(command))):
            self.brakes+=1;self.last_command=np.zeros(3);return self.last_command.copy(),True
        self.tracker.update(f)
        valid=(f.ranges>.05)&(f.ranges<9.95)&np.isfinite(f.ranges)
        world=f.position+f.offset+f.rays[valid]*f.ranges[valid,None]
        motion=self.tracker.point_velocities(world,e.estimated_pos)
        points=world-e.estimated_pos+motion*e.sensor_age
        command=np.clip(command,-.5,.5);n=np.linalg.norm(command)
        if n>.5:command*=.5/n
        clearance=.55+.15*min(e.sensor_age,.35)
        def score(commands):
            p=np.zeros((len(commands),3));vel=np.tile(v,(len(commands),1));minimum=np.full(len(commands),np.inf)
            for i in range(12):
                vel+=np.clip((commands*1.5-vel)/.35,-getattr(e,'prediction_acceleration',3.),getattr(e,'prediction_acceleration',3.))*.1;p+=vel*.1
                if len(points):
                    delta=p[:,None,:]-points[None,:,:]-motion[None,:,:]*((i+1)*.1)
                    distance=np.linalg.norm(delta,axis=2)
                    minimum=np.minimum(minimum,distance.min(1))
                # Compact returns are treated as vertical collision columns, not
                # isolated dots that could be dodged between elevation beams.
                for track in self.tracker.tracks:
                    if self.tracker.is_static(track) or f.stamp-track.stamp>.7:continue
                    tv=track.velocity.copy()
                    if track.count<3:tv[:]=0
                    centre=track.centre[:2]+tv[:2]*(f.stamp-track.stamp+e.sensor_age+(i+1)*.1)
                    half=np.maximum(track.half[:2],[.45,.45])
                    gap=np.maximum(np.abs(p[:,:2]+e.estimated_pos[:2]-centre)-half,0)
                    minimum=np.minimum(minimum,np.linalg.norm(gap,axis=1))
                xyz=p+e.estimated_pos
                margin=np.minimum(xyz-[.1,.1,.1],[9.9,9.9,3.9]-xyz).min(1)
                minimum=np.minimum(minimum,margin)
            return minimum
        initial=score(command[None])[0]
        if initial>=clearance:self.last_command=command;self.last_clearance=initial;return command,False
        candidates=[np.zeros(3),np.clip(-v/1.5,-.5,.5)]
        for a in np.arange(8)*np.pi/4:
            for speed in (.25,.5):candidates.append([np.cos(a)*speed,np.sin(a)*speed,0.])
        candidates.extend([[0,0,.35],[0,0,-.35],command*.5]);candidates=np.asarray(candidates)
        minimum=score(candidates);valid=minimum>=clearance
        if valid.any():
            preference=np.sum(candidates*command,axis=1)-.12*np.linalg.norm(candidates-command,axis=1)+.06*np.minimum(minimum,1.5)
            preference[~valid]=-np.inf;index=int(np.argmax(preference))
        else:self.unavoidable+=1;index=int(np.argmax(minimum))
        result=candidates[index];self.last_clearance=float(minimum[index]);self.last_command=result.copy()
        if np.linalg.norm(result)<.05:self.brakes+=1
        else:self.escapes+=1
        return result,True
