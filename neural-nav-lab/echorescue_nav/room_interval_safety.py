"""Declared-prior corroboration affects only additional provisional risks."""
import numpy as np
from .room_fast_safety import FastStrictFaceShield,FastCoherentShield
from .room_map_intervals import IntervalMapObservation as MapObservation,TRANSLATION_ENVELOPE
from .room_map_forecast import MapForecast

class MapForecastLayer(FastCoherentShield):
    def observe(self,velocity):
        cap=super().observe(velocity)
        if self.forecast is not None and self.map_observation.ready:
            f=self.forecast;boxes=self.static_prior.boxes+self.map_observation.bias+np.array([[-TRANSLATION_ENVELOPE]*3,[TRANSLATION_ENVELOPE]*3])
            self.forecast=MapForecast(f.position,f.now,f.points,f.tracks,f.hazards,f.acceleration,f.unknown_speed,boxes)
        return cap

class MappedShield(FastStrictFaceShield,MapForecastLayer):
    def __init__(self,env,prior=None):
        super().__init__(env);self.static_prior=prior if prior is not None else env.declared_static_prior
        self.map_observation=MapObservation(self.static_prior);self.map_proofs={};self.map_retired=[]
    def _risk_tracks(self,frame,now,position):
        risks=super()._risk_tracks(frame,now,position);extras=self.provisional_hypotheses;ids={id(q) for q in extras};base=[q for q in risks if id(q) not in ids]
        self.map_observation.update(frame);self.map_retired=[];kept=[]
        self.map_proofs={k:v for k,v in self.map_proofs.items() if now-k[0]<=2.}
        points=frame.position+frame.offset+frame.rays*frame.ranges[:,None]
        valid=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)&(points[:,2]>.65)&(points[:,2]<3.35)
        for q in extras:
            states=[s for s in self.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8]
            key=(float(q.stamp),tuple(float(v) for v in q.centre))
            if not q.retained and abs(q.stamp-frame.stamp)<=1e-8 and states:
                take=valid&np.all(np.abs(points-q.centre)<=states[0].half+.06,axis=1);indices=np.flatnonzero(take);patch=points[take]
                az=np.arctan2(frame.rays[take,1],frame.rays[take,0])
                supported=bool(self.map_observation.ready and 4<=len(patch)<=512 and np.ptp(patch[:,2])>=.25 and len(np.unique(np.round(az/.005)))>=2 and self.map_observation.matched[take].all())
                self.map_proofs[key]=dict(supported=supported,source_stamp=float(q.stamp),point_count=len(patch),boxes=sorted(set(int(v) for v in self.map_observation.box_ids[take] if v>=0)),map_sha256=self.static_prior.sha256,
                    source_origin=(frame.position+frame.offset-self.map_observation.bias).tolist(),source_rays=frame.rays[take].tolist() if len(patch)<=512 else [],source_ranges=frame.ranges[take].tolist() if len(patch)<=512 else [])
            proof=self.map_proofs.get(key)
            moving=any(s.moving for s in states)
            if self.map_observation.ready and proof is not None and proof['supported'] and states and not moving:
                self.map_retired.append(dict(centre=q.centre.tolist(),stamp=float(q.stamp),retained=bool(q.retained),**proof))
            else:kept.append(q)
        if len(self.map_proofs)>512:
            for k in sorted(self.map_proofs,key=lambda k:k[0])[:-512]:del self.map_proofs[k]
        self.provisional_hypotheses=kept;self.provisional_count=len(kept);self.provisional_retained_count=sum(q.retained for q in kept)
        result=base+kept;self.confirmed_count=sum(not q.uncertain for q in result);self.uncertain_count=sum(q.uncertain for q in result);self.retained_count=sum(q.retained for q in result)
        return result
