"""Same frozen moving-room geometry, explicitly denser 128x13 sensing."""
import json
from pathlib import Path
import numpy as np
from . import room_traffic_world as base
from .geometry import directions
layout=base.layout
evaluation_boxes=base.evaluation_boxes
native_env=base.native_env

def make_env():
    env=base.make_env();env.body_rays=np.vstack((directions(128,13),[[0,0,1],[0,0,-1]]));return env

def generate_world(destination,seed):
    import xml.etree.ElementTree as ET
    data=base.generate_world(destination,seed);tree=ET.parse(destination)
    scan=tree.getroot().find("world/model[@name='drone']//sensor[@name='lidar']/lidar/scan")
    scan.find('horizontal/samples').text='128';scan.find('vertical/samples').text='13'
    ET.indent(tree);tree.write(destination,encoding='unicode')
    data['sensor_configuration']=dict(horizontal=128,vertical=13,cpu_extra_vertical_beams=2,scope='same world geometry, dense sensing')
    Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2));return data
