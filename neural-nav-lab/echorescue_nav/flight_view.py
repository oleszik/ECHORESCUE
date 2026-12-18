"""Read-only flight telemetry. Does not change qualified planning or inference."""
import time
import numpy as np
from .training import atomic_json


class ObservedPlanner:
    """Delegate to the original planner, recording its exact returned waypoint."""
    def __init__(self,planner):
        self.delegate=planner;self.latest_waypoint=None
    def waypoint(self,*args,**kwargs):
        result=self.delegate.waypoint(*args,**kwargs)
        self.latest_waypoint=np.array(result,copy=True)
        return result
    def __getattr__(self,name):return getattr(self.delegate,name)


class FlightView:
    def __init__(self,agent,path):
        self.agent=agent;self.path=path;self.sequence=0;self.latest=None
        self.agent.planner=ObservedPlanner(agent.planner)
    def publish(self,env,rotation,offset,trail,episode,family,info=None):
        planner=self.agent.planner
        rays=np.asarray(env.dense_rays);ranges=np.asarray(env.dense_ranges)
        valid=np.isfinite(ranges)&(ranges>.05)&(ranges<9.95)
        body=rays[valid]*ranges[valid,None]+getattr(env,'sensor_offset',np.zeros(3))
        world=body@np.asarray(rotation).T+env.pos
        occupied=np.argwhere(planner.occupied)
        occupied=(occupied+.5)*planner.res
        if len(occupied)>2500:occupied=occupied[::int(np.ceil(len(occupied)/2500))]
        k=int(planner.cell(env.pos)[2]);cells=np.zeros(tuple(planner.shape[:2]),np.uint8)
        cells[planner.seen[:,:,k]]=1
        cells[planner.blocked(env.pos)[:,:,k]]=3
        cells[planner.occupied[:,:,k]]=2
        self.sequence+=1
        snapshot=dict(phase='flying',sequence=self.sequence,wall_time=time.time(),episode=episode,family=family,
                      source='Native Gazebo LiDAR; sensor-built map',position=env.pos.tolist(),goal=env.goal.tolist(),
                      heading=float(np.arctan2(rotation[1,0],rotation[0,0])),lidar_body=body.tolist(),lidar_world=world.tolist(),
                      map_points=occupied.tolist(),route=[p.tolist() for p in planner.path],
                      waypoint=planner.latest_waypoint.tolist() if planner.latest_waypoint is not None else None,
                      trail=[np.asarray(p).tolist() for p in trail[-900:]],replans=planner.replans,map_updates=planner.map_updates,
                      sensor_age_s=float(info.get('sensor_age_s',0)) if info else 0.,
                      success=bool(info.get('success',False)) if info else False,
                      map_width=int(planner.shape[0]),map_height=int(planner.shape[1]),map_resolution=planner.res,
                      map_altitude=float((k+.5)*planner.res),map_cells=cells.ravel().tolist())
        self.latest=snapshot
        atomic_json(self.path,snapshot)
        return snapshot

    def restarting(self):
        if self.latest is None:return
        snapshot=dict(self.latest)
        self.sequence+=1;snapshot.update(sequence=self.sequence,wall_time=time.time(),phase='restarting',replans=0,map_updates=0,route=[],waypoint=None,trail=[],lidar_body=[],lidar_world=[],map_points=[],map_cells=[],position=None)
        atomic_json(self.path,snapshot)
