"""Bounded measured surface interpolation, vetoed by historical free rays."""
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
from .room_background_memory import SurfaceMemory

class SurfaceReferenceMemory(SurfaceMemory):
    def __init__(self):
        super().__init__();self.segments=[];self.free_frames=deque(maxlen=12);self.free_stamp=-np.inf
    def rebuild(self):
        super().rebuild();self.segments=[]
        p=self._points
        for axis in (0,1):
            if not len(p):continue
            bins=np.floor(p[:,axis]/.10).astype(int);tangent=1-axis
            for key in np.unique(bins):
                index=np.flatnonzero(bins==key);index=index[np.argsort(p[index,tangent])]
                for a,b in zip(index[:-1],index[1:]):
                    if .03<=p[b,tangent]-p[a,tangent]<=1. and abs(p[b,axis]-p[a,axis])<=.08:
                        self.segments.append((p[a,:2].copy(),p[b,:2].copy(),max(self._mature[a],self._mature[b])))
    def invalidate(self,frame,risks,hazards,now):
        super().invalidate(frame,risks,hazards,now)
        if frame.stamp>self.free_stamp:
            self.free_frames.append((float(frame.stamp),(frame.position+frame.offset).copy(),cKDTree(frame.rays),frame.ranges.copy()));self.free_stamp=frame.stamp
    def support(self,points,cutoff):
        if self.tree is None or len(points)<4 or np.ptp(points[:,2])<.25:return 0.,float('nan')
        k=min(8,len(self._points));distance,index=self.tree.query(points[:,:2],k=k);distance=np.asarray(distance).reshape(len(points),k);index=np.asarray(index).reshape(len(points),k)
        age=self._mature[index];reference=np.where((distance<=.14)&(age<=cutoff+1e-8),age,np.inf).min(1)
        lo=points[:,:2].min(0)-.10;hi=points[:,:2].max(0)+.10
        for a,b,stamp in self.segments:
            if stamp>cutoff+1e-8 or np.any(np.maximum(a,b)<lo) or np.any(np.minimum(a,b)>hi):continue
            delta=b-a;t=np.clip((points[:,:2]-a)@delta/max(float(delta@delta),1e-12),0.,1.);d=np.linalg.norm(points[:,:2]-a-t[:,None]*delta,axis=1)
            reference=np.minimum(reference,np.where(d<=.10,stamp,np.inf))
        # An interpolated span must not turn a previously observed empty gap
        # into background. This veto also protects point-based associations.
        for stamp,origin,tree,ranges in self.free_frames:
            if stamp>cutoff+1e-8:continue
            delta=points-origin;length=np.linalg.norm(delta,axis=1);valid=length>.1
            if not valid.any():continue
            ids=np.flatnonzero(valid);angle,rays=tree.query(delta[valid]/length[valid,None],k=2);r=ranges[rays]
            free=(angle[:,1]<.07)&np.isfinite(r).all(1)&(r>.1).all(1)&(r.min(1)>length[valid]+.20)
            reference[ids[free]]=np.inf
        matched=np.isfinite(reference)
        return float(matched.mean()),float(reference[matched].max()) if matched.any() else float('nan')
