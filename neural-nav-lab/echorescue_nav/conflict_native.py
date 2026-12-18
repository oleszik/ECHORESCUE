"""V9 continuous physical missions, preserving the qualified physics and safety."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .stress_native import StressNativeEnv
from .dynamic_native import DynamicNativeEnv
from .conflict_scenes import make_scene,actor_from_dict
from .conflict_sensing import EchoSensor
from .conflict_safety import BackupShield
from .outage_safety import OutagePipeline,RecoveryShield
from .robust_native import RobustNativeEnv
from .dynamic_sensing import DynamicShield
from .dynamic_gap_tracking import GapAwareShield
from .gazebo import generate,add,solid,inertial,plugin
class ConflictNativeEnv(StressNativeEnv):
    def __init__(self,metadata,stage=3,backup=False):
        self.backup=backup;self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf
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

    @property
    def control_goal(self):return self.goal
    def _observation(self):
        obs=super()._observation()
        if self.echo_sensor is not None:
            boxes=np.concatenate((np.asarray(self.scene['boxes']),[np.array([p-m.half,p+m.half]) for p,m in zip(self.mover_positions,self.movers)]))
            self.echo_frame=self.echo_sensor.measure(self.stamp,self.pos,self.estimated_pos,self.rotation,boxes);self.echo_age=self.stamp-self.echo_frame.stamp
        return obs
    def reset(self,*,seed=None,options=None):
        self.echo_sensor=None
        obs,info=DynamicNativeEnv.reset(self,seed=seed,options=options)
        self.pipeline=OutagePipeline(self.pipeline,self.scene['outages'],self.motion_epoch)
        self.shield=BackupShield(self) if self.backup else RecoveryShield(self)
        self.echo_sensor=EchoSensor(int(seed));obs=self._observation();return obs,info
    def step(self,action):
        obs,r,t,tr,info=DynamicNativeEnv.step(self,action)
        info.update(backup_cycles=getattr(self.shield,'backup_cycles',0),backup_mode=getattr(self.shield,'backup_mode','hold' if self.sensor_age>.35 else 'lidar'))
        return obs,r,t,tr,info

def generate_conflict_world(destination,family,seed):
    scene=make_scene(family,seed);generate(destination,seed,0);tree=ET.parse(destination);world=tree.getroot().find('world')
    scan=world.find("model[@name='drone']//sensor[@name='lidar']/lidar/scan");scan.find('horizontal/samples').text='64';scan.find('vertical/samples').text='13'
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
