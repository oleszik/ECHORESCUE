"""Object-owned measured surface references with explicit structural evidence."""
from types import SimpleNamespace
import numpy as np
from .room_background_patches_safety import PatchBackgroundShield
from .room_background_surfaces_memory import SurfaceReferenceMemory
from .room_provisional_robust_safety import RobustProvisionalShield

class GeometryBackgroundShield(PatchBackgroundShield):
    def __init__(self,env):super().__init__(env);self.background=SurfaceReferenceMemory()
    def structural_surface(self,q,states,stamp,patch):
        if any(s.moving for s in states) or len(patch)<4:return False
        if any(getattr(p,'surface_motion',False) and np.linalg.norm(p.centre[:2]-q.centre[:2])<.45 for p in self.tracker.tracks):return False
        supported=[self.provisional_bank.wall_supported(SimpleNamespace(centre=p,half=states[0].half),self.tracker.segments,stamp) for p in patch]
        return bool(np.mean(supported)>=.90)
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
            structural=self.structural_surface(q,states,frame.stamp,patch)
            approved=any(np.linalg.norm(p[:2]-q.centre[:2])<.25 for p,t in self.background_approved)
            birth=q.stamp-q.observed_span;cutoff=frame.stamp-.05 if q.retained or approved else birth-.05
            ratio,reference=self.background.support(patch,cutoff)
            # Weak/coherent motion does not prove a mover, but it does prevent
            # an unconfirmed object from training or resolving its own map.
            if ratio>=.90 and (not suspicion or reference<=birth-.05 or structural):
                suppressed.append(dict(centre=q.centre.tolist(),stamp=float(q.stamp),retained=bool(q.retained),support_fraction=ratio,reference_mature_stamp=reference,reference_cutoff=cutoff,kind='approved_surface' if approved else ('retained_surface' if q.retained else 'preexisting_surface'),support_source=source,surface_observation_stamp=float(q.stamp),structural_surface=bool(structural)))
                self.background_approved.append((q.centre.copy(),float(now)));self.background_approved=self.background_approved[-128:]
            else:
                kept.append(q)
                if (q.visible or suspicion) and not structural:blockers.append(q)
        if len(self.background_patches)>512:
            keys=sorted(self.background_patches,key=lambda k:k[0])
            for k in keys[:-512]:del self.background_patches[k]
        self.background_suppressed=suppressed;self.provisional_hypotheses=kept;self.provisional_count=len(kept);self.provisional_retained_count=sum(q.retained for q in kept)
        self.background.learn(points,frame.stamp,blockers)
        result=base+kept;self.confirmed_count=sum(not q.uncertain for q in result);self.uncertain_count=sum(q.uncertain for q in result);self.retained_count=sum(q.retained for q in result)
        return result
