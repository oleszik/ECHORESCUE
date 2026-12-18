"""V13 signed-clearance measured-track veto after recovery; V11 sources stay frozen."""
import numpy as np
from .conflict_safety import BackupShield
from .dynamic_gap_tracking import GapAwareTracker
from .robust_sensing import valid_frame
class EscapeShield(BackupShield):
    def __init__(self,env):
        super().__init__(env);self.return_tracker=GapAwareTracker();self.return_interventions=0;self.return_best_effort=0;self.return_margin=np.inf
    def filter(self,command,velocity,ranges=None,rays=None,age=0.):
        e=self.env;f=e.frame;v=np.asarray(velocity,float)
        # Backup must not override invalid localization/velocity with a fresh echo.
        if not np.all(np.isfinite(e.estimated_pos)) or not np.all(np.isfinite(v)):
            self.last_command=np.zeros(3);return self.last_command.copy(),True
        normal,changed=super().filter(command,v,ranges,rays,age)
        if not valid_frame(f) or not np.isfinite(e.sensor_age) or not 0<=e.sensor_age<=.35 or self.gate.mode not in ['normal','ramp']:return normal,changed
        self.return_tracker.update(f)
        tracks=[q for q in self.return_tracker.tracks if f.stamp-q.stamp<=.6 and (not self.return_tracker.is_static(q) or np.linalg.norm(q.velocity)>.12)]
        # Independent history survives brief freshness holds. Long gaps still
        # expire through measured timestamps; no actor identity is retained.
        if not tracks:return normal,changed
        cap=.5
        if self.gate.mode=='ramp':cap=min(.5,.15+.35*max(0,f.stamp+e.sensor_age-self.gate.ramp_start))
        candidates=[normal,np.zeros(3)]
        for a in np.arange(8)*np.pi/4:candidates.append([np.cos(a)*cap,np.sin(a)*cap,0.])
        candidates=np.asarray(candidates);p=np.zeros_like(candidates);vel=np.tile(v,(len(candidates),1));minimum=np.full(len(candidates),np.inf)
        hit=(f.ranges>.05)&(f.ranges<9.95)&np.isfinite(f.ranges);points=f.position+f.offset+f.rays[hit]*f.ranges[hit,None]-e.estimated_pos
        last=np.zeros(len(candidates));acc=getattr(e,'prediction_acceleration',3.)
        for i in range(18):
            future=(i+1)*.1;vel+=np.clip((candidates*1.5-vel)/.35,-acc,acc)*.1;p+=vel*.1
            clearance=np.full(len(candidates),np.inf)
            for q in tracks:
                history=getattr(q,'history',[]);certain=q.count>=5 and len(history)>=5 and history[-1][0]-history[0][0]>=.4
                tv=q.velocity.copy()
                uncertainty=.15 if certain else .55
                centre=q.centre+tv*(f.stamp-q.stamp+e.sensor_age+future);half=np.maximum(q.half[:2],[.55,.55])+uncertainty*future
                delta=np.abs(p[:,:2]+e.estimated_pos[:2]-centre[:2])-half
                # Signed AABB distance distinguishes shallow from deep overlap.
                # Clipping interior distances to zero makes unsafe candidates tie.
                signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(axis=1),0)
                clearance=np.minimum(clearance,signed)
            if len(points):clearance=np.minimum(clearance,np.linalg.norm(p[:,None,:]-points[None,:,:],axis=2).min(1))
            xyz=p+e.estimated_pos;clearance=np.minimum(clearance,np.minimum(xyz-[.2,.2,.4],[9.8,9.8,3.6]-xyz).min(1))
            minimum=np.minimum(minimum,clearance);last=clearance
        self.return_margin=float(minimum[0])
        if minimum[0]>=.45:return normal,changed
        feasible=minimum>=.45
        if feasible.any():
            preference=-np.linalg.norm(candidates-normal,axis=1)+.25*np.minimum(last,2.);preference[~feasible]=-np.inf;index=int(np.argmax(preference))
        else:
            self.return_best_effort+=1;best=minimum.max();ties=minimum>=best-1e-6;index=int(np.argmax(np.where(ties,last,-np.inf)))
        safe=candidates[index].copy();self.last_command=safe;self.return_interventions+=1;return safe,True
