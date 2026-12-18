"""Bounded measured-surface reference; no simulator/map/object labels enter it."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial import cKDTree

@dataclass
class SurfaceCell:
    point:np.ndarray
    first:float
    last:float
    count:int=1
    mature:float=float('inf')

class SurfaceMemory:
    resolution=.10
    max_cells=12000
    def __init__(self):self.cells={};self.last_stamp=-np.inf;self.cleared=0;self._points=np.empty((0,3));self._mature=np.empty(0);self.tree=None
    def rebuild(self):
        rows=[s for s in self.cells.values() if np.isfinite(s.mature)]
        self._points=np.array([s.point for s in rows]).reshape(-1,3);self._mature=np.array([s.mature for s in rows]);self.tree=cKDTree(self._points[:,:2]) if rows else None
    def invalidate(self,frame,risks,hazards,now):
        keys=list(self.cells)
        if not keys:return
        p=np.array([self.cells[k].point for k in keys]);remove=np.array([now-self.cells[k].last>30. for k in keys])
        for q in risks:
            grow=.2+.8*max(0.,now-q.stamp)
            remove|=np.all(np.abs(p[:,:2]-q.centre[:2])<=q.half[:2]+grow,axis=1)
        for stamp,points in hazards:
            if len(points):remove|=cKDTree(points[:,:2]).query(p[:,:2])[0]<.25
        # Clear an old reference only when two nearby valid rays see beyond it.
        origin=frame.position+frame.offset;delta=p-origin;length=np.linalg.norm(delta,axis=1);near=(length>0.1)&(length<4.5)
        if near.any():
            index=np.flatnonzero(near);distance,rays=cKDTree(frame.rays).query(delta[near]/length[near,None],k=2);ranges=frame.ranges[rays]
            free=(distance[:,1]<.07)&np.isfinite(ranges).all(1)&(ranges>.1).all(1)&(ranges.min(1)>length[near]+.20)
            remove[index[free]]=True
        for k,bad in zip(keys,remove):
            if bad:del self.cells[k]
        self.cleared+=int(remove.sum());self.rebuild()
    def support(self,points,cutoff):
        if self.tree is None or len(points)<4 or np.ptp(points[:,2])<.25:return 0.,float('nan')
        distance,index=self.tree.query(points[:,:2]);matched=(distance<=.14)&(self._mature[index]<=cutoff+1e-8)
        return float(matched.mean()),float(np.max(self._mature[index[matched]])) if matched.any() else float('nan')
    def learn(self,points,stamp,blockers):
        if stamp<=self.last_stamp:return
        self.last_stamp=stamp;p=np.asarray(points);p=p[(p[:,2]>.65)&(p[:,2]<3.35)]
        keep=np.ones(len(p),bool)
        for q in blockers:keep&=~np.all(np.abs(p[:,:2]-q.centre[:2])<=q.half[:2]+.10,axis=1)
        p=p[keep]
        if len(p):
            bins=np.round(p[:,:2]/self.resolution).astype(int);_,indices=np.unique(bins,axis=0,return_index=True)
            for i in indices:
                key=tuple(bins[i]);old=self.cells.get(key)
                if old is None:self.cells[key]=SurfaceCell(p[i].copy(),float(stamp),float(stamp))
                else:
                    old.count+=1;old.last=float(stamp)
                    # Keep an actual measured reference, not a dilated voxel.
                    old.point=.5*(old.point+p[i])
                    if old.count>=3 and stamp-old.first>=.2-1e-8:old.mature=min(old.mature,float(stamp))
        if len(self.cells)>self.max_cells:
            ordered=sorted(self.cells,key=lambda k:self.cells[k].last)
            for k in ordered[:len(self.cells)-self.max_cells]:del self.cells[k]
        self.rebuild()
