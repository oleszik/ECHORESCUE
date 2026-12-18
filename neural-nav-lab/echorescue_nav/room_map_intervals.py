"""Conservative map contradiction checks for a declared translation envelope.

A ray crossing the eroded box must hit the original box for every origin
translation within the componentwise envelope. A grazing nominal hit alone
cannot establish contradictory free space. This is a declared measurement
model, not a proof that Gaussian errors are absolutely bounded.
"""
import numpy as np
from .room_static_prior import MapObservation,expected_hits

TRANSLATION_ENVELOPE=.06
RANGE_ENVELOPE=.10


def guaranteed_hits(origin,rays,boxes,envelope=TRANSLATION_ENVELOPE):
    eroded=np.asarray(boxes)+np.array([[envelope]*3,[-envelope]*3])
    usable=np.all(eroded[:,1]>eroded[:,0],axis=1)
    if not usable.any():return np.full(len(rays),10.),np.full(len(rays),-1,int)
    distance,index=expected_hits(origin,rays,eroded[usable])
    mapping=np.flatnonzero(usable)
    return distance,np.where(index>=0,mapping[np.maximum(index,0)],-1)


class IntervalMapObservation(MapObservation):
    def update(self,frame):
        if frame.stamp<=self.stamp:return
        previous=set(self.invalidated)
        super().update(frame)
        self.invalidated=previous
        origin=frame.position+frame.offset-self.bias
        nominal,_=expected_hits(origin,frame.rays,self.prior.boxes)
        upper,ids=guaranteed_hits(origin,frame.rays,self.prior.boxes)
        hit=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)
        # Positive residuals lie behind the declared first solid. Allow the
        # explicit range envelope there, without widening foreground support.
        delta=frame.ranges-nominal
        self.matched=hit&(nominal>.1)&(nominal<9.9)&(delta>=-.06)&(delta<=RANGE_ENVELOPE)
        self.summary['matched_fraction']=float(self.matched.sum()/max(int(hit.sum()),1))
        free=hit&(upper>.1)&(upper<9.5)&(frame.ranges>upper+RANGE_ENVELOPE)
        for i in np.unique(ids[free]):
            if i>=0 and np.count_nonzero(free&(ids==i))>=2:self.invalidated.add(int(i))
        inside=bool(np.any(np.all((origin>=self.prior.boxes[:,0])&(origin<=self.prior.boxes[:,1]),axis=1)))
        self.ready=bool(min(self.summary['axis_support'],default=0)>=12 and np.max(np.abs(self.bias))<=.15 and self.summary['matched_fraction']>=.65 and not inside and not self.invalidated)
        self.summary.update(ready=self.ready,reason='validated' if self.ready else 'map_or_registration_mismatch',invalidated_boxes=sorted(self.invalidated),contradiction_kind='eroded_box_guaranteed_hit',translation_envelope_m=TRANSLATION_ENVELOPE,range_envelope_m=RANGE_ENVELOPE,contradiction_rays=int(free.sum()))
