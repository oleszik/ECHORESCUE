"""V7 native schedules; reuse V6 physics, collision evaluation and motion driver."""
import json,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .dynamic_native import DynamicNativeEnv
from .robust_native import RobustNativeEnv
from .dynamic_gap_tracking import GapAwareShield
from .dynamic_sensing import DynamicShield
from .stress_scenes import actor_from_dict,make_scene,StressScene,ScenarioMetrics
from .gazebo import generate,add,solid,inertial,plugin

class StressNativeEnv(DynamicNativeEnv):
    def __init__(self,metadata,stage=3):
        self.mover_odom={};self.dynamic_active=False
        RobustNativeEnv.__init__(self,metadata,stage);self.shield=DynamicShield(self)
        self.movers=[actor_from_dict(d) for d in self.scene['movers']];self.mover_positions=[m.position(0) for m in self.movers]
        from gz.msgs.odometry_pb2 import Odometry
        from gz.msgs.contacts_pb2 import Contacts
        self.node.subscribe(Contacts,'/neural/contacts',self._contacts)
        self.mover_publishers=[]
        for i in range(len(self.movers)):
            self.mover_publishers.append(self.node.advertise(f'/dynamic/mover_{i}/cmd_vel',self.Twist))
            def callback(msg,index=i):
                with self.lock:self.mover_odom[index]=msg
            self.node.subscribe(Odometry,f'/dynamic/mover_{i}/odometry',callback)
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options);self.shield=GapAwareShield(self)
        d=self.scene;scene=StressScene(d['family'],d['seed'],self.pos.copy(),np.array(d['goal']),np.array(d['boxes']),self.movers,d['yaw'])
        self.audit=ScenarioMetrics(scene);return obs,dict(info,**self.audit.serial())
    def step(self,action):
        obs,reward,term,trunc,info=super().step(action)
        with self.lock:
            v=self.mover_odom[0].twist.linear;velocity=np.array([v.x,v.y,v.z])
        self.audit.update(self.pos,self.mover_positions[0],velocity,self.dynamic_time);info.update(self.audit.serial())
        return obs,reward,term,trunc,info
    def close(self):
        super().close()
        for topic in ['/neural/odometry','/neural/lidar','/neural/imu','/neural/contacts']+[f'/dynamic/mover_{i}/odometry' for i in range(len(self.movers))]:self.node.unsubscribe(topic)

def generate_stress_world(destination,family,seed):
    scene=make_scene(family,seed);generate(destination,seed,0);tree=ET.parse(destination);world=tree.getroot().find('world')
    for model in list(world.findall('model')):
        if model.get('name','').startswith('obstacle_') and int(model.get('name').split('_')[-1])>=6:world.remove(model)
    world.find("model[@name='drone']/pose").text=' '.join(map(str,scene.start))+f' 0 0 {scene.yaw}'
    for i,(lo,hi) in enumerate(scene.boxes[6:],6):
        model=ET.SubElement(world,'model',name=f'obstacle_{i}');add(model,'static','true');add(model,'pose',' '.join(map(str,(lo+hi)/2))+' 0 0 0');solid(ET.SubElement(model,'link',name='body'),'box',' '.join(map(str,hi-lo)))
    for i,m in enumerate(scene.movers):
        model=ET.SubElement(world,'model',name=f'mover_{i}');add(model,'pose',' '.join(map(str,m.position(0)))+' 0 0 0')
        link=ET.SubElement(model,'link',name='body');add(link,'gravity','false');inertial(link,1000,300);solid(link,'box',' '.join(map(str,m.half*2)))
        link.find('visual/material/diffuse').text='.65 .12 .8 1'
        plugin(model,'velocity-control','VelocityControl',topic=f'/dynamic/mover_{i}/cmd_vel')
        plugin(model,'odometry-publisher','OdometryPublisher',dimensions=3,odom_publish_frequency=50,odom_topic=f'/dynamic/mover_{i}/odometry',odom_frame='world',robot_base_frame=f'mover_{i}')
    goal=ET.SubElement(world,'model',name='GREEN_GOAL');add(goal,'static','true');add(goal,'pose',' '.join(map(str,scene.goal))+' 0 0 0')
    visual=ET.SubElement(ET.SubElement(goal,'link',name='goal'),'visual',name='goal_marker');add(visual,'visibility_flags',2);add(visual,'transparency',.5);add(ET.SubElement(ET.SubElement(visual,'geometry'),'sphere'),'radius',.35);add(ET.SubElement(visual,'material'),'diffuse','0 1 .1 1')
    ET.indent(tree);tree.write(destination,encoding='unicode');data=scene.serial();Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2));return data
