"""Persistent sensor-confirmed structure plus explicitly clearable transient hits."""
import numpy as np
from .dynamic_sensing import TemporalPlanner
from .robust_sensing import valid_frame

class StructuralTemporalPlanner(TemporalPlanner):
    def __init__(self):super().__init__();self.structure=np.zeros(tuple(self.shape),bool)
    def update(self,position,rays,ranges,rotation=None,sensor_offset=None):
        f=self.frame
        if not valid_frame(f) or (self.last_stamp is not None and f.stamp<=self.last_stamp):return
        # The structural layer never resists an explicit free-space observation.
        valid=np.isfinite(f.ranges)&(f.ranges>.05);r=f.rays[valid];d=np.clip(f.ranges[valid],0,10);origin=f.position+f.offset
        sample=np.arange(0,10,self.res)
        free=origin+r[:,None,:]*np.minimum(sample[None,:,None],np.maximum(0,d-.35)[:,None,None])
        cells=self.cell(free.reshape(-1,3));free_grid=np.zeros_like(self.occupied);free_grid[tuple(cells.T)]=True
        old=self.occupied.copy();cleared_before=self.cleared
        self.structure[free_grid]=False
        super().update(position,rays,ranges,rotation,sensor_offset)
        # Promote only points belonging to a long contiguous observed surface.
        # A moving compact body inside a doorway must not inherit the wall's
        # plane label merely because it momentarily crosses that plane.
        points=origin+r[d<9.95]*d[d<9.95,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        planes={(axis,round(value/.1)*.1) for axis,value,stamp in self.tracker.planes if f.stamp-stamp<1.}
        for axis,value in planes:
            q=points[np.abs(points[:,axis]-value)<.18]
            if len(q)<6:continue
            tangent=1-axis;order=np.argsort(q[:,tangent]);q=q[order]
            for part in np.split(q,np.flatnonzero(np.diff(q[:,tangent])>1.)+1):
                if len(part)>=6 and np.ptp(part[:,tangent])>2.2:
                    chosen=self.cell(part);self.structure[tuple(chosen.T)]=True
        self.occupied|=self.structure
        self.cleared=cleared_before+int(np.count_nonzero(old&~self.occupied))
