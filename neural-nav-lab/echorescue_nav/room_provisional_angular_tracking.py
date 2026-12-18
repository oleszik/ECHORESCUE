"""Measured short-wall support for provisional hypotheses only."""
import numpy as np
from .room_provisional_settled_tracking import SettledProvisionalBank

def angular_wall_spans(points,stamp):
    p=np.asarray(points);p=p[(p[:,2]>.65)&(p[:,2]<3.35)] if len(p) else p
    spans=[]
    for axis in (0,1):
        if not len(p):continue
        bins=np.floor(p[:,axis]/.15).astype(int);tangent=1-axis
        for key in np.unique(bins):
            q=p[bins==key]
            if len(q)<6:continue
            q=q[np.argsort(q[:,tangent])]
            for part in np.split(q,np.flatnonzero(np.diff(q[:,tangent])>1.)+1):
                if len(part)>=6 and np.ptp(part[:,tangent])>=.8 and np.std(part[:,axis])<=.05:
                    spans.append((axis,float(np.median(part[:,axis])),float(part[:,tangent].min()),float(part[:,tangent].max()),float(stamp)))
    return spans[:80]
