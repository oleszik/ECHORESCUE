"""Object-owned measured patches prevent nearby surfaces resolving wrong risks."""
import numpy as np
from .room_background_safety import BackgroundShield
from .room_provisional_robust_safety import RobustProvisionalShield

class PatchBackgroundShield(BackgroundShield):
    def __init__(self,env):super().__init__(env);self.background_patches={}
    @staticmethod
    def suspected_motion(states):
        if any(s.moving for s in states):return True
        if not states:return True
        for s in states:
            if len(s.history)<3 or s.history[-1][0]-s.history[0][0]<.2-1e-8:return True
            t=np.array([v[0] for v in s.history]);p=np.array([v[1] for v in s.history]);t-=t.mean();p-=p.mean(0)
            v=np.sum(t[:,None]*p,axis=0)/max(float(t@t),1e-8);fit=1.-float(np.sum((p-t[:,None]*v)**2))/max(float(np.sum(p**2)),1e-9)
            if np.linalg.norm(v)>.2 or (np.linalg.norm(v)>.08 and fit>=.7):return True
        return False
    def _risk_tracks(self,frame,now,position):
        risks=RobustProvisionalShield._risk_tracks(self,frame,now,position);extras=self.provisional_hypotheses;ids={id(q) for q in extras};base=[q for q in risks if id(q) not in ids]
        hit=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9);points=frame.position+frame.offset+frame.rays[hit]*frame.ranges[hit,None];points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        if frame.stamp>self.background_stamp:
            self.background.invalidate(frame,base,self.cloud_hazards,now);self.background_stamp=frame.stamp
        self.background_approved=[(p,t) for p,t in self.background_approved if now-t<=30. and not any(np.all(np.abs(p[:2]-q.centre[:2])<=q.half[:2]+.3) for q in base)]
        self.background_patches={k:p for k,p in self.background_patches.items() if now-k[0]<=.8+1e-8}
        kept=[];suppressed=[];blockers=list(base)
        for q in extras:
            states=[s for s in self.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8]
            suspicion=self.suspected_motion(states)
            if any(s.moving for s in states) or not states:kept.append(q);blockers.append(q);continue
            half=states[0].half;key=(float(q.stamp),tuple(float(v) for v in q.centre))
            patch=points[np.all(np.abs(points-q.centre)<=half+.06,axis=1)]
            if not q.retained:
                if len(patch)>=4 and np.ptp(patch[:,2])>=.25:self.background_patches[key]=patch.copy()
                source='current_observation'
            else:
                patch=self.background_patches.get(key,np.empty((0,3)));source='cached_observation'
            approved=any(np.linalg.norm(p[:2]-q.centre[:2])<.25 for p,t in self.background_approved)
            birth=q.stamp-q.observed_span;cutoff=frame.stamp-.05 if q.retained or approved else birth-.05
            ratio,reference=self.background.support(patch,cutoff)
            # Weak/coherent motion does not prove a mover, but it does prevent
            # an unconfirmed object from training or resolving its own map.
            if ratio>=.90 and (not suspicion or reference<=birth-.05):
                suppressed.append(dict(centre=q.centre.tolist(),stamp=float(q.stamp),retained=bool(q.retained),support_fraction=ratio,reference_mature_stamp=reference,reference_cutoff=cutoff,kind='approved_surface' if approved else ('retained_surface' if q.retained else 'preexisting_surface'),support_source=source,surface_observation_stamp=float(q.stamp)))
                self.background_approved.append((q.centre.copy(),float(now)));self.background_approved=self.background_approved[-128:]
            else:
                kept.append(q)
                if q.visible or suspicion:blockers.append(q)
        if len(self.background_patches)>512:
            keys=sorted(self.background_patches,key=lambda k:k[0])
            for k in keys[:-512]:del self.background_patches[k]
        self.background_suppressed=suppressed;self.provisional_hypotheses=kept;self.provisional_count=len(kept);self.provisional_retained_count=sum(q.retained for q in kept)
        self.background.learn(points,frame.stamp,blockers)
        result=base+kept;self.confirmed_count=sum(not q.uncertain for q in result);self.uncertain_count=sum(q.uncertain for q in result);self.retained_count=sum(q.retained for q in result)
        return result
