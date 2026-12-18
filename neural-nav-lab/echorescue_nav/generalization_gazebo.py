"""Native Gazebo detour worlds and measured sensor-to-world transforms."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .gazebo import generate,add,solid
from .generalization import make_scene


def generate_generalization(destination,family,seed):
    generate(destination,seed,0)
    scene=make_scene(family,seed)
    tree=ET.parse(destination);world=tree.getroot().find('world')
    world.find("model[@name='drone']/pose").text=' '.join(map(str,scene.start))+' 0 0 0'
    for i,(lo,hi) in enumerate(scene.boxes[6:],6):
        model=ET.SubElement(world,'model',name=f'obstacle_{i}')
        add(model,'static','true');add(model,'pose',' '.join(map(str,(lo+hi)/2))+' 0 0 0')
        link=ET.SubElement(model,'link',name='body');solid(link,'box',' '.join(map(str,hi-lo)))
        link.find('visual/material/diffuse').text='.8 .16 .08 1'
    goal=ET.SubElement(world,'model',name='GREEN_GOAL');add(goal,'static','true')
    add(goal,'pose',' '.join(map(str,scene.goal))+' 0 0 0')
    visual=ET.SubElement(ET.SubElement(goal,'link',name='goal'),'visual',name='goal_marker')
    add(visual,'visibility_flags',2);add(visual,'transparency',.5)
    sphere=ET.SubElement(ET.SubElement(visual,'geometry'),'sphere');add(sphere,'radius',.35)
    add(ET.SubElement(visual,'material'),'diffuse','0 1 .1 1')
    ET.indent(tree);tree.write(destination,encoding='unicode')
    data=scene.serial();data['difficulty']=0;data['controller']='Gazebo MulticopterVelocityControl'
    Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2))
    return data


def sensor_frame(env):
    with env.lock:
        q=env.odom.pose.orientation
        x,y,z,w=q.x,q.y,q.z,q.w
        rotation=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                           [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                           [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
        odom=env.odom.header.stamp;scan=env.scan.header.stamp
        age=max(0.,odom.sec+odom.nsec*1e-9-scan.sec-scan.nsec*1e-9)
    return rotation,rotation@env.sensor_offset,age
