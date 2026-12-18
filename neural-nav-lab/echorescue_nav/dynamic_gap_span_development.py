"""Gap-aware static evidence: a plane does not make traffic inside its gaps static."""
import numpy as np
import heapq,time
from .dynamic_sensing import MotionTracker,DynamicShield,DynamicAgent
from .dynamic_structure import StructuralTemporalPlanner
from .robust_sensing import valid_frame,MAX_AGE
from .mapping import VoxelPlanner

class GapAwareTracker(MotionTracker):
    def __init__(self):super().__init__();self.segments=[]
    def update(self,frame):
        if not valid_frame(frame) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):return
        # Confirmed static spans persist; later short views must not make walls move.
        existing=self.segments.copy()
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
        for track in self.tracks:
            if track.stamp!=frame.stamp:continue
            local=points[np.all(np.abs(points[:,:2]-track.centre[:2])<=track.half[:2]+.1,axis=1)]
            if len(local):track.observed_half=np.max(np.abs(local-track.centre),axis=0)
            track.sensor_origin=(frame.position+frame.offset).copy()
    def is_static(self,track):
        return any(track.half[a]<=.45 and abs(track.centre[a]-v)<.35 and lo-.65<=track.centre[1-a]<=hi+.65 for a,v,lo,hi,t in self.segments)

class GapAwarePlanner(StructuralTemporalPlanner):
    def __init__(self):super().__init__();self.tracker=GapAwareTracker()

class GapAwareAgent(DynamicAgent):
    def __init__(self,model):super().__init__(model);self.planner=GapAwarePlanner()

class GapAwareShield(DynamicShield):
    def __init__(self,env):super().__init__(env);self.tracker=GapAwareTracker()
