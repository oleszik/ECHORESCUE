"""Measured compact-body tracking with 0.35 m connectivity for 128-column LiDAR.
Original tracker sources remain frozen; no simulator identities are accepted.
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import linear_sum_assignment
from .dynamic_sensing import Track
from .robust_sensing import valid_frame

class MotionTracker:
    """Compact vertical clusters; static planar backgrounds are excluded by span.

    No simulator labels, model poses, boxes or trajectories are accepted.
    """
    def __init__(self):self.tracks=[];self.last_stamp=None;self.max_speed=.65;self.planes=[]
    def update(self,frame):
        if not valid_frame(frame) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):return
        self.last_stamp=frame.stamp
        valid=(frame.ranges>.05)&(frame.ranges<9.95)&np.isfinite(frame.ranges)
        points=frame.position+frame.offset+frame.rays[valid]*frame.ranges[valid,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        # Collapse vertical duplicates before XY connected components.
        if len(points):
            _,indices=np.unique(np.floor(points/.15).astype(int),axis=0,return_index=True);points=points[indices]
        # Persistent long axis-aligned surfaces are static-plane evidence.
        # This suppresses apparent wall motion caused by changing visibility.
        self.planes=[p for p in self.planes if frame.stamp-p[2]<3.]
        for axis in (0,1):
            if not len(points):continue
            bins=np.floor(points[:,axis]/.2).astype(int)
            for b in np.unique(bins):
                q=points[bins==b]
                if len(q)>=6 and np.ptp(q[:,1-axis])>2.2:
                    value=float(np.median(q[:,axis]));self.planes.append((axis,value,frame.stamp))
        # Keep a bounded recent plane cache.
        self.planes=self.planes[-80:]
        groups=[]
        if len(points)>=3:
            parent=np.arange(len(points))
            def root(i):
                while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
                return i
            for a,b in cKDTree(points[:,:2]).query_pairs(.35):
                ra,rb=root(a),root(b)
                if ra!=rb:parent[ra]=rb
            labels=np.array([root(i) for i in range(len(points))])
            for label in np.unique(labels):
                p=points[labels==label]
                if len(p)<3:continue
                lo,hi=p.min(0),p.max(0)
                if max(hi[:2]-lo[:2])>1.9:continue
                centre=(hi+lo)/2;half=np.maximum((hi-lo)/2,[.20,.20,.4])
                groups.append((centre,half))
        old=[t for t in self.tracks if frame.stamp-t.stamp<.8];used=set();new=[]
        if old and groups:
            costs=np.array([[np.linalg.norm(t.centre[:2]-c[:2]) for c,h in groups] for t in old])
            for i,j in zip(*linear_sum_assignment(costs)):
                t=old[i];c,h=groups[j];dt=frame.stamp-t.stamp
                if costs[i,j]>.6+self.max_speed*dt:continue
                v=np.clip((c-t.centre)/max(dt,.05),-.8,.8);v[2]=0
                v=.55*t.velocity+.45*v
                new.append(Track(c,h,v,frame.stamp,t.count+1));used.add(j);old[i]=None
        for j,(c,h) in enumerate(groups):
            if j not in used:new.append(Track(c,h,np.zeros(3),frame.stamp))
        new.extend(t for t in old if t is not None)
        self.tracks=new
    def is_static(self,track):
        return any(track.half[a]<=.25 and abs(track.centre[a]-v)<.24 for a,v,stamp in self.planes)
    def point_velocities(self,points,position):
        velocities=np.zeros_like(points)
        for t in self.tracks:
            if self.is_static(t):continue
            inside=np.all(np.abs(points[:,:2]-t.centre[:2])<t.half[:2]+.3,axis=1)
            if t.count>=3:velocities[inside]=t.velocity
            else:velocities[inside]=0
        return velocities

class GapAwareTracker(MotionTracker):
    def __init__(self):super().__init__();self.segments=[]
    def update(self,frame):
        if not valid_frame(frame) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):return
        # Confirmed static spans persist; later short views must not make walls move.
        previous=self.tracks.copy()
        valid=(frame.ranges>.05)&(frame.ranges<9.95)&np.isfinite(frame.ranges)
        points=frame.position+frame.offset+frame.rays[valid]*frame.ranges[valid,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        for axis in (0,1):
            if not len(points):continue
            bins=np.floor(points[:,axis]/.2).astype(int)
            for b in np.unique(bins):
                q=points[bins==b]
                if len(q)<6:continue
                tangent=1-axis;q=q[np.argsort(q[:,tangent])]
                for part in np.split(q,np.flatnonzero(np.diff(q[:,tangent])>1.)+1):
                    if len(part)>=6 and np.ptp(part[:,tangent])>1.6:
                        self.segments.append((axis,float(np.median(part[:,axis])),float(part[:,tangent].min()),float(part[:,tangent].max()),frame.stamp))
        merged=[]
        for axis,value,lo,hi,stamp in self.segments:
            for index,(a,v,l,h,t) in enumerate(merged):
                if a==axis and abs(v-value)<.15 and max(l,lo)<=min(h,hi)+.5:
                    merged[index]=(a,(v+value)/2,min(l,lo),max(h,hi),max(t,stamp));break
            else:merged.append((axis,value,lo,hi,stamp))
        self.segments=merged[-80:]
        super().update(frame)
        # A multi-scan velocity estimate reduces apparent lateral motion from
        # changing face visibility. Match histories without simulator identities.
        if previous and self.tracks:
            costs=np.array([[np.linalg.norm(t.centre[:2]-q.centre[:2]) for q in self.tracks] for t in previous])
            links={j:previous[i] for i,j in zip(*linear_sum_assignment(costs)) if costs[i,j]<.8}
        else:links={}
        for index,track in enumerate(self.tracks):
            if track.stamp!=frame.stamp:continue
            old=links.get(index);history=list(getattr(old,'history',[])) if old is not None else []
            history=[h for h in history if frame.stamp-h[0]<=1.2]
            history.append((frame.stamp,track.centre.copy()));track.history=history
            if len(history)>=5 and history[-1][0]-history[0][0]>=.4:
                times=np.array([h[0] for h in history]);values=np.array([h[1] for h in history]);times-=times.mean()
                track.velocity=np.clip(np.sum(times[:,None]*(values-values.mean(0)),axis=0)/np.sum(times**2),-.65,.65);track.velocity[2]=0
            else:track.velocity[:]=0
    def is_static(self,track):
        return any(track.half[a]<=.45 and abs(track.centre[a]-v)<.35 and lo-.65<=track.centre[1-a]<=hi+.65 for a,v,lo,hi,t in self.segments)
