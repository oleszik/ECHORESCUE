"""Measured short-wall support for provisional hypotheses only."""
import numpy as np
from .room_provisional_settled_tracking import SettledProvisionalBank

def short_wall_spans(points,stamp):
    p=np.asarray(points);p=p[(p[:,2]>.65)&(p[:,2]<3.35)] if len(p) else p
    spans=[]
    for axis in (0,1):
        if not len(p):continue
        bins=np.floor(p[:,axis]/.15).astype(int);tangent=1-axis
        for key in np.unique(bins):
            q=p[bins==key]
            if len(q)<12:continue
            q=q[np.argsort(q[:,tangent])]
            for part in np.split(q,np.flatnonzero(np.diff(q[:,tangent])>.35)+1):
                if len(part)>=12 and np.ptp(part[:,tangent])>=.8 and np.std(part[:,axis])<=.05:
                    spans.append((axis,float(np.median(part[:,axis])),float(part[:,tangent].min()),float(part[:,tangent].max()),float(stamp)))
    return spans[:80]

class WallProvisionalBank(SettledProvisionalBank):
    def __init__(self):super().__init__();self.extra_segments=[]
    def update(self,tracks,segments,stamp,now,position):
        # Do not mutate the legacy tracker's segments or classification.
        return super().update(tracks,list(segments)+self.extra_segments,stamp,now,position)
