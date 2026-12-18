"""Scan-history evidence for motion; no scene, object identities or goals."""
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
from .robust_sensing import valid_frame
from .room_uncertain_tracking import GapAwareTracker as PreviousTracker

class SurfaceEvidence:
    def __init__(self):self.frames=deque(maxlen=24);self.last_stamp=None;self.novel=np.empty((0,3))
    def update(self,frame):
        if not valid_frame(frame) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):return
        self.last_stamp=frame.stamp;self.novel=np.empty((0,3))
        hits=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)
        points=frame.position+frame.offset+frame.rays[hits]*frame.ranges[hits,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        past=[q for q in self.frames if .7<=frame.stamp-q[0]<=1.8]
        if past and len(points):
            stamp,origin,rays,ranges,oldpoints=past[0]
            if len(oldpoints):
                # XY sampling is dense; vertical beam spacing must not create
                # novelty when a static vertical face is resampled.
                distance=cKDTree(oldpoints[:,:2]).query(points[:,:2])[0]
                selected=points[distance>.18]
                if len(selected):
                    delta=selected-origin;length=np.linalg.norm(delta,axis=1);unit=delta/length[:,None]
                    neighbors=cKDTree(rays).query_ball_point(unit,.07)
                    free=np.array([len(ids)>=2 and np.min(ranges[ids])>d+.18 for ids,d in zip(neighbors,length)])
                    selected=selected[free]
                    # Reject isolated edge/noise returns. A compact, vertically
                    # supported region must occupy measured prior free space.
                    if len(selected)>=4:
                        labels=cKDTree(selected[:,:2]).query_pairs(.35);parent=np.arange(len(selected))
                        def root(i):
                            while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
                            return i
                        for a,b in labels:
                            a,b=root(a),root(b)
                            if a!=b:parent[a]=b
                        group=np.array([root(i) for i in range(len(selected))]);kept=[]
                        for label in np.unique(group):
                            q=selected[group==label]
                            if len(q)>=4 and np.ptp(q[:,2])>.25 and np.max(np.ptp(q[:,:2],axis=0))<1.6 and len(np.unique(np.round(q[:,:2]/.06),axis=0))>=2:kept.append(q)
                        if kept:self.novel=np.concatenate(kept)
        # Keep max-range beams as measured free-space evidence. Require >=2
        # neighboring rays above, so one dropout cannot clear an occupied edge.
        valid=np.isfinite(frame.ranges)&(frame.ranges>.1)
        self.frames.append((float(frame.stamp),(frame.position+frame.offset).copy(),frame.rays[valid].copy(),frame.ranges[valid].copy(),points.copy()))

class GapAwareTracker(PreviousTracker):
    def __init__(self):super().__init__();self.evidence=SurfaceEvidence()
    def update(self,frame):
        if not valid_frame(frame) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):return
        old=self.tracks.copy();super().update(frame);self.evidence.update(frame)
        novel=self.evidence.novel
        for q in self.tracks:
            evidence=bool(len(novel) and np.count_nonzero(np.all(np.abs(novel-q.centre)<q.half+.25,axis=1))>=4)
            matches=[p for p in old if np.linalg.norm(p.centre-q.centre)<.65]
            previous=max((getattr(p,'motion_evidence_stamp',-np.inf) for p in matches),default=-np.inf)
            q.motion_evidence_stamp=float(frame.stamp) if evidence else previous
            q.surface_motion=bool(frame.stamp-q.motion_evidence_stamp<=.5)
            if not q.surface_motion:q.velocity[:]=0.
    def is_static(self,track):return super().is_static(track) or not getattr(track,'surface_motion',False)
