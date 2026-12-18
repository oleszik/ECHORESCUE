"""Mapped solids remain collision obstacles when a motion proxy is retired."""
import numpy as np
from .room_motion_forecast import MotionForecast,Risk

class CombinedDistance:
    def __init__(self,raw,position,boxes):self.raw=raw;self.position=position;self.boxes=boxes
    def query(self,relative):
        points=np.asarray(relative);single=points.ndim==1;points=points.reshape(-1,3)
        result=np.full(len(points),np.inf) if self.raw is None else np.asarray(self.raw.query(points)[0])
        world=points+self.position
        for lo,hi in self.boxes:
            gap=np.maximum(np.maximum(lo-world,world-hi),0.)
            result=np.minimum(result,np.linalg.norm(gap,axis=1))
        if single:return float(result[0]),0
        return result,np.zeros(len(result),int)

class MapForecast(MotionForecast):
    def __init__(self,position,now,points,tracks,hazards,acceleration,unknown_speed,boxes):
        super().__init__(position,now,points,tracks,hazards,acceleration,unknown_speed)
        self.map_boxes=np.array(boxes,copy=True);self.map_boxes.flags.writeable=False
        self.point_tree=CombinedDistance(self.point_tree,self.position,self.map_boxes)
    def after_detection_loss(self,delay=.1):
        risks=[Risk(q.centre,np.maximum(q.half,[.5,.5,.4]),np.zeros(3),q.stamp-delay,True,True) for q in self.tracks]
        return MapForecast(self.position,self.now,self.points,risks,self.hazards,self.acceleration,self.unknown_speed,self.map_boxes)
