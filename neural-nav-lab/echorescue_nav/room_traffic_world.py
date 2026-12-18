"""Evaluator/sensor adapter for cluttered rooms with continuously moving solids.

Trajectories are environment truth, never inputs to navigation or its shield.
"""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from .room_clutter_world import layout as clutter_layout
from .dynamic_scenes import Mover,moving_collision
from .geometry import swept_collision

def layout(seed):
    data=clutter_layout(seed);r=np.random.default_rng(seed+3191)
    movers=[Mover(np.array([x,y,1.5]),np.array([0.,a,0.]),np.array([.25,.25,1.3]),float(r.uniform(.14,.18) if x<7 else r.uniform(.18,.24)),float(r.uniform(-np.pi,np.pi))) for x,y,a in [(5.9,5.,2.2),(8.45,5.,1.7)]]
    for m in movers:
        for t in np.linspace(0,2*np.pi/m.omega,121):
            if swept_collision(m.position(t),m.position(t),np.asarray(data['boxes']),.36):raise ValueError('Traffic path intersects static scene')
    data.update(family='room_traffic',movers=[m.serial() for m in movers])
    data['evaluation']['traffic_scope']='two continuous solid oscillating occupants; <=0.408 m/s; evaluator-only paths'
    return data

def evaluation_boxes(env,scan_stamp=None):
    if hasattr(env,'dynamic_scene'):
        static=env.dynamic_scene.boxes;movers=env.dynamic_scene.movers
        t=env.steps*env.dt if scan_stamp is None else scan_stamp
        return np.concatenate((static,[m.box(t) for m in movers]))
    # Native truth is registered from actual odometry, not the requested path.
    t=env.stamp if scan_stamp is None else scan_stamp
    rows=[]
    for history,m,p in zip(env.traffic_history,env.movers,env.mover_positions):
        h=list(history)
        if h:
            times=np.array([q[0] for q in h]);values=np.array([q[1] for q in h]);p=np.array([np.interp(t,times,values[:,i]) for i in range(3)])
        rows.append(np.array([p-m.half,p+m.half]))
    return np.concatenate((env.boxes,rows))

def make_env():
    from .mission_env import make_env as factory
    from .robust_sensing import SensorPipeline,yaw_rotation
    from .conflict_sensing import EchoSensor
    env=factory('v6','crossing');original=env.reset
    def reset(*,seed=None,options=None):
        original(seed=seed,options=options);data=layout(int(seed));scene=SimpleNamespace(**{k:np.array(v) if k in ['start','goal','boxes'] else v for k,v in data.items()});scene.movers=[Mover.from_dict(m) for m in data['movers']]
        env.scene=env.dynamic_scene=scene;env.pos=scene.start.copy();env.goal=scene.goal.copy();env.path=[env.pos.copy()];env.velocity=np.zeros(3);env.accel=np.zeros(3);env.pipeline=SensorPipeline(int(seed),3);env.yaw=data['yaw'];env.rotation=yaw_rotation(env.yaw);env.echo_sensor=EchoSensor(int(seed));env.min_dynamic_clearance=np.inf;env.encounter_steps=0
        return env._observe(),env._info()
    original_step=env.step
    def step(action):
        obs,reward,term,trunc,info=original_step(action)
        t=env.steps*env.dt
        info['max_mover_displacement']=max(np.linalg.norm(m.position(t)-m.position(0.)) for m in env.dynamic_scene.movers)
        env.traffic_displacement=max(getattr(env,'traffic_displacement',0.),info['max_mover_displacement'])
        info['max_mover_displacement']=env.traffic_displacement
        return obs,reward,term,trunc,info
    env.reset=reset;env.step=step;return env

def generate_world(destination,seed):
    import xml.etree.ElementTree as ET
    from . import room_world
    from .gazebo import add,solid,inertial,plugin
    data=layout(seed);old=room_world.layout
    try:room_world.layout=layout;room_world.generate_world(destination,seed)
    finally:room_world.layout=old
    tree=ET.parse(destination);world=tree.getroot().find('world')
    for i,record in enumerate(data['movers']):
        m=Mover.from_dict(record);model=ET.SubElement(world,'model',name=f'mover_{i}');add(model,'pose',' '.join(map(str,m.position(0)))+' 0 0 0')
        link=ET.SubElement(model,'link',name='body');add(link,'gravity','false');inertial(link,1000,300);solid(link,'box',' '.join(map(str,m.half*2)));link.find('visual/material/diffuse').text='.65 .12 .8 1'
        plugin(model,'velocity-control','VelocityControl',topic=f'/dynamic/mover_{i}/cmd_vel')
        plugin(model,'odometry-publisher','OdometryPublisher',dimensions=3,odom_publish_frequency=50,odom_topic=f'/dynamic/mover_{i}/odometry',odom_frame='world',robot_base_frame=f'mover_{i}')
    ET.indent(tree);tree.write(destination,encoding='unicode');Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2));return data

def native_env(metadata):
    from collections import deque
    from .dynamic_native import DynamicNativeEnv
    from .conflict_sensing import EchoSensor
    class RoomTrafficNative(DynamicNativeEnv):
        def __init__(self):
            self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf;self.traffic_history=[]
            super().__init__(metadata,3);self.traffic_history=[deque(maxlen=100) for _ in self.movers]
        def _sync(self):
            super()._sync()
            if hasattr(self,'mover_positions'):
                for h,p in zip(self.traffic_history,self.mover_positions):
                    if not h or h[-1][0]<self.stamp:h.append((self.stamp,p.copy()))
        def _observation(self):
            obs=super()._observation()
            if self.echo_sensor is not None:
                self.echo_frame=self.echo_sensor.measure(self.stamp,self.pos,self.estimated_pos,self.rotation,evaluation_boxes(self));self.echo_age=self.stamp-self.echo_frame.stamp
            return obs
        def reset(self,*,seed=None,options=None):
            self.echo_sensor=None;obs,info=super().reset(seed=seed,options=options);self.echo_sensor=EchoSensor(int(seed));return self._observation(),info
        def close(self):
            super().close()
            for topic in ['/neural/odometry','/neural/lidar','/neural/imu','/neural/contacts']+[f'/dynamic/mover_{i}/odometry' for i in range(len(self.movers))]:self.node.unsubscribe(topic)
    return RoomTrafficNative()
