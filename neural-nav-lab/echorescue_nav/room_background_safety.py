"""Retire only extra provisional hypotheses supported by measured background."""
import numpy as np
from .room_provisional_robust_safety import RobustProvisionalShield
from .room_background_memory import SurfaceMemory

class BackgroundShield(RobustProvisionalShield):
    def __init__(self,env):
        super().__init__(env);self.background=SurfaceMemory();self.background_suppressed=[];self.background_approved=[];self.background_stamp=-np.inf
    def observe(self,velocity):
        self.background_suppressed=[]
        return super().observe(velocity)
    def _risk_tracks(self,frame,now,position):
        risks=super()._risk_tracks(frame,now,position);extras=self.provisional_hypotheses;ids={id(q) for q in extras};base=[q for q in risks if id(q) not in ids]
        hit=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)
        points=frame.position+frame.offset+frame.rays[hit]*frame.ranges[hit,None];points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        if frame.stamp>self.background_stamp:
            self.background.invalidate(frame,base,self.cloud_hazards,now);self.background_stamp=frame.stamp
        self.background_approved=[(p,t) for p,t in self.background_approved if now-t<=30. and not any(np.all(np.abs(p[:2]-q.centre[:2])<=q.half[:2]+.3) for q in base)]
        kept=[];suppressed=[]
        for q in extras:
            states=[s for s in self.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8]
            if not states or any(s.moving for s in states):kept.append(q);continue
            original=next((p for p in self.tracker.tracks if np.linalg.norm(p.centre[:2]-q.centre[:2])<.3),None)
            half=np.minimum(q.half,np.array([.45,.45,2.])) if original is None else original.half
            local=points[np.all(np.abs(points[:,:2]-q.centre[:2])<=half[:2]+.08,axis=1)]
            approved=any(np.linalg.norm(p[:2]-q.centre[:2])<.25 for p,t in self.background_approved)
            birth=q.stamp-q.observed_span
            cutoff=frame.stamp-.05 if q.retained or approved else birth-.05
            ratio,reference=self.background.support(local,cutoff)
            if ratio>=.90:
                suppressed.append(dict(centre=q.centre.tolist(),stamp=float(q.stamp),retained=bool(q.retained),support_fraction=ratio,reference_mature_stamp=reference,reference_cutoff=cutoff,kind='approved_surface' if approved else ('retained_surface' if q.retained else 'preexisting_surface')))
                self.background_approved.append((q.centre.copy(),float(now)));self.background_approved=self.background_approved[-128:]
            else:kept.append(q)
        self.background_suppressed=suppressed;self.provisional_hypotheses=kept;self.provisional_count=len(kept);self.provisional_retained_count=sum(q.retained for q in kept)
        # Visible unknown objects cannot train their own background reference.
        self.background.learn(points,frame.stamp,base+[q for q in kept if q.visible])
        result=base+kept;self.confirmed_count=sum(not q.uncertain for q in result);self.uncertain_count=sum(q.uncertain for q in result);self.retained_count=sum(q.retained for q in result)
        return result
