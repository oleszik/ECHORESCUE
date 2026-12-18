"""V5 noisy localization and time-registered delayed LiDAR; no geometry inputs."""
from dataclasses import dataclass
from collections import deque
from types import SimpleNamespace
import numpy as np
from .geometry import directions
from .mapping import VoxelPlanner
from .search import PredictiveShield

MAX_AGE=.35

def valid_frame(frame):
    return (frame is not None and np.isfinite(frame.stamp) and np.all(np.isfinite(frame.position))
            and np.all(np.isfinite(frame.offset)) and np.all(np.isfinite(frame.rays))
            and np.count_nonzero(np.isfinite(frame.ranges)&(frame.ranges>.05))>=8)


def yaw_rotation(yaw):
    c,s=np.cos(yaw),np.sin(yaw)
    return np.array([[c,-s,0],[s,c,0],[0,0,1.]])

def quaternion_rotation(q):
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

@dataclass
class ScanFrame:
    stamp:float
    position:np.ndarray
    rays:np.ndarray  # measured rays rotated into world frame
    ranges:np.ndarray
    offset:np.ndarray

class SensorPipeline:
    def __init__(self,seed=0,stage=3):
        self.rng=np.random.default_rng(seed);self.stage=stage
        self.bias=self.rng.uniform(-.06,.06,3) if stage>=2 else np.zeros(3)
        self.drift=np.zeros(3);self.last_time=None;self.history=deque(maxlen=12)
        self.base_delay=int(self.rng.integers(0,2)) if stage>=3 else 0
        self.last_scan=None;self.current=None;self.last_pose=None;self.offset_history=deque(maxlen=40)
    def estimate(self,position,stamp):
        if self.last_time is None or stamp>self.last_time+1e-6:
            dt=.1 if self.last_time is None else min(.2,stamp-self.last_time)
            if self.stage>=2:self.drift=np.clip(self.drift+self.rng.normal(0,.006*np.sqrt(dt),3),-.03,.03)
            self.last_time=stamp
            self.offset_history.append((stamp,(self.bias+self.drift).copy()))
        self.last_pose=np.asarray(position)+self.bias+self.drift
        return self.last_pose.copy()
    def offset_at(self,stamp):
        if not self.offset_history:return self.bias+self.drift
        times=np.array([x[0] for x in self.offset_history]);values=np.array([x[1] for x in self.offset_history])
        return np.array([np.interp(stamp,times,values[:,i]) for i in range(3)])
    def scan(self,stamp,measured_position,rays,ranges,rotation,offset):
        if self.last_scan is None or stamp>self.last_scan+1e-6:
            ranges=np.clip(np.asarray(ranges)+self.rng.normal(0,.025,len(ranges)),0,10)
            ranges[self.rng.random(len(ranges))<.04]=10
            frame=ScanFrame(float(stamp),np.asarray(measured_position).copy(),np.asarray(rays)@rotation.T,ranges,np.asarray(offset).copy())
            self.history.append(frame);self.last_scan=stamp
            lag=self.base_delay+(int(self.rng.integers(0,2)) if self.stage>=3 else 0)
            self.current=self.history[max(0,len(self.history)-1-lag)]
        return self.current

class RegisteredPlanner(VoxelPlanner):
    def __init__(self):super().__init__();self.frame=None;self.last_stamp=None
    def update(self,position,rays,ranges,rotation=None,sensor_offset=None):
        f=self.frame
        if f is None or f.stamp==self.last_stamp:return
        super().update(f.position,f.rays,f.ranges,sensor_offset=f.offset);self.last_stamp=f.stamp

def compensated_cloud(frame,position):
    valid=np.isfinite(frame.ranges)&(frame.ranges>.05)&(frame.ranges<9.95)
    points=frame.position+frame.offset+frame.rays[valid]*frame.ranges[valid,None]-position
    distance=np.linalg.norm(points,axis=1);valid=distance>.02
    return points[valid]/distance[valid,None],distance[valid]

def observation(position,goal,velocity,accel,frame):
    # Canonical world-frame policy beams, reconstructed from measured hit points.
    rays,ranges=compensated_cloud(frame,position);features=np.full(48,10.)
    canonical=directions()
    if len(ranges):
        similarity=canonical@rays.T
        # Occupied returns in each angular cone; missing beams remain max range.
        for i,row in enumerate(similarity):
            near=row>np.cos(.22)
            if near.any():features[i]=ranges[near].min()
    return np.clip(np.r_[(goal-position)/10,velocity/2,accel/12,features/10,np.zeros(72)],-1,1).astype(np.float32)

class RobustShield:
    def __init__(self,env):
        self.env=env;self.view=SimpleNamespace(dense_rays=np.empty((0,3)),dense_ranges=np.empty(0),prediction_acceleration=getattr(env,'prediction_acceleration',3.))
        self.inner=PredictiveShield(self.view,.65)
    def filter(self,command,velocity,ranges=None,rays=None,age=0.):
        e=self.env;f=e.frame
        if not valid_frame(f) or not np.isfinite(e.sensor_age) or not np.all(np.isfinite(e.estimated_pos)) or e.sensor_age<0 or e.sensor_age>MAX_AGE or np.count_nonzero(np.isfinite(f.ranges)&(f.ranges>.05))<8:
            return np.zeros(3),True
        r,d=compensated_cloud(f,e.estimated_pos);self.view.dense_rays=r;self.view.dense_ranges=d
        return self.inner.filter(command,velocity,None,None)

class RobustAgent:
    def __init__(self,model):self.model=model;self.planner=RegisteredPlanner();self.target=None
    def act(self,obs,position,goal,frame,age):
        if not valid_frame(frame) or not np.isfinite(age) or age<0 or age>MAX_AGE or not np.all(np.isfinite(position)) or not np.all(np.isfinite(goal)) or np.count_nonzero(np.isfinite(frame.ranges)&(frame.ranges>.05))<8:return np.zeros(3)
        self.planner.frame=frame
        self.target=self.planner.waypoint(position,goal,frame.rays,frame.ranges)
        local=obs.copy();local[:3]=np.clip((self.target-position)/10,-1,1)
        if np.linalg.norm(self.target-position)<.05:return np.zeros(3)
        action,_=self.model.predict(local,deterministic=True)
        return np.asarray(action)
