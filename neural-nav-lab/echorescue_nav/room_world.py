"""Task floor plan and isolated CPU/native room-scene sensor adapters."""
import json
from pathlib import Path
import numpy as np
from .geometry import room_boxes

def layout(seed):
    r=np.random.default_rng(seed);doors=[float(r.uniform(2.8,3.2)),float(r.uniform(6.8,7.2))];z=float(r.uniform(1.8,2.2))
    rooms=[[[0.,0.],[3.1,10.]],[[3.4,0.],[6.6,10.]],[[6.9,0.],[10.,10.]]]
    blocks=[]
    for x,y in zip([3.1,6.6],doors):blocks.extend([[[x,0,0],[x+.3,y-1.4,4]],[[x,y+1.4,0],[x+.3,10,4]]])
    goals=[dict(room=0,position=[1.6,5.,z]),dict(room=0,position=[1.6,2.,z]),dict(room=0,position=[1.6,8.,z]),dict(room=1,position=[2.1,doors[0],z],transit=True),dict(room=1,position=[4.7,doors[0],z]),dict(room=1,position=[5.,5.,z]),dict(room=1,position=[5.3,8.,z]),dict(room=2,position=[5.5,doors[1],z],transit=True),dict(room=2,position=[8.4,doors[1],z]),dict(room=2,position=[8.4,5.,z]),dict(room=2,position=[8.4,2.,z])]
    task=dict(rooms=rooms,goals=goals,doors=doors,prior='supplied room bounds and inspection sites; no obstacle truth sent to controller')
    return dict(family='room_exploration',seed=seed,start=[1.2,5.,z],goal=[8.4,doors[1],z],boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),np.asarray(blocks))).tolist(),difficulty=0,yaw=float(r.uniform(-np.pi,np.pi)),task=task,survey_hold_s=0.)

def make_env():
    from .mission_env import make_env as factory
    from .mission_safety import MissionShield
    from .conflict_sensing import EchoSensor
    from types import SimpleNamespace
    from .robust_sensing import SensorPipeline,yaw_rotation
    env=factory('static','connected_rooms');original=env.reset
    def reset(*,seed=None,options=None):
        original(seed=seed,options=options);data=layout(int(seed));env.pos=np.array(data['start']);env.goal=np.array(data['goal']);env.boxes=np.array(data['boxes']);env.path=[env.pos.copy()];env.velocity=np.zeros(3);env.accel=np.zeros(3);env.scene=SimpleNamespace(**{k:np.array(v) if k in ['start','goal','boxes'] else v for k,v in data.items()});env.pipeline=SensorPipeline(int(seed),3);env.yaw=data['yaw'];env.rotation=yaw_rotation(env.yaw);env.echo_sensor=EchoSensor(int(seed));env.shield=MissionShield(env)
        return env._observe(),env._info()
    env.reset=reset;return env

def generate_world(destination,seed):
    import xml.etree.ElementTree as ET
    from .gazebo import generate,add,solid
    data=layout(seed);generate(destination,seed,0);tree=ET.parse(destination);world=tree.getroot().find('world')
    for model in list(world.findall('model')):
        if model.attrib['name'].startswith('obstacle_'):world.remove(model)
    for i,(lo,hi) in enumerate(np.array(data['boxes'])):
        model=ET.SubElement(world,'model',name=f'obstacle_{i}');add(model,'static','true');add(model,'pose',' '.join(map(str,(lo+hi)/2))+' 0 0 0');solid(ET.SubElement(model,'link',name='body'),'box',' '.join(map(str,hi-lo)))
    world.find("model[@name='drone']/pose").text=' '.join(map(str,data['start']))+f" 0 0 {data['yaw']}"
    scan=world.find("model[@name='drone']//sensor[@name='lidar']/lidar/scan");scan.find('horizontal/samples').text='64';scan.find('vertical/samples').text='13'
    ET.indent(tree);tree.write(destination,encoding='unicode');Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2));return data

def native_env(metadata):
    from .robust_native import RobustNativeEnv
    from .mission_safety import MissionShield
    from .conflict_sensing import EchoSensor
    class RoomNative(RobustNativeEnv):
        def __init__(self):self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf;super().__init__(metadata,3)
        def _observation(self):
            obs=super()._observation()
            if self.echo_sensor is not None:self.echo_frame=self.echo_sensor.measure(self.stamp,self.pos,self.estimated_pos,self.rotation,self.boxes);self.echo_age=self.stamp-self.echo_frame.stamp
            return obs
        def reset(self,*,seed=None,options=None):
            self.echo_sensor=None;obs,info=super().reset(seed=seed,options=options);self.echo_sensor=EchoSensor(int(seed));self.shield=MissionShield(self);return self._observation(),info
        def close(self):
            super().close()
            for topic in ['/neural/odometry','/neural/lidar','/neural/imu','/neural/contacts']:self.node.unsubscribe(topic)
    return RoomNative()
