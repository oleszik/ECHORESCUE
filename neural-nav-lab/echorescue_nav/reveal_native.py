"""V8 physical survey/navigation missions, preserving V7 physics and safety."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .stress_native import StressNativeEnv
from .dynamic_native import DynamicNativeEnv
from .reveal_scenes import make_scene,RevealMetrics
from .gazebo import generate,add,solid,inertial,plugin
class RevealNativeEnv(StressNativeEnv):
    @property
    def control_goal(self):return np.array(self.scene['start']) if self.dynamic_time<self.scene['survey_hold_s'] else self.goal
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options);self.audit=RevealMetrics(make_scene(self.scene['family'],self.scene['seed']),self.pos.copy());return obs,dict(info,**self.audit.serial())
    def step(self,action):
        if self.dynamic_time<self.scene['survey_hold_s']:action=2*np.clip(.8*(np.array(self.scene['start'])-self.estimated_pos)-.2*self.velocity,-.5,.5)
        obs,r,t,tr,info=DynamicNativeEnv.step(self,action)
        with self.lock:
            v=self.mover_odom[0].twist.linear;v=np.array([v.x,v.y,v.z])
        self.audit.update(self.pos,self.mover_positions[0],v,self.dynamic_time,self.shield.tracker);info.update(self.audit.serial());return obs,r,t,tr,info

def generate_reveal_world(destination,family,seed):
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
