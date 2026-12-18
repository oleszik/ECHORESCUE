"""V15 native near-outage and older sinusoidal-actor adapters."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .conflict_native import ConflictNativeEnv,generate_conflict_world
from .dynamic_native import DynamicNativeEnv,generate_dynamic_world
from .conflict_sensing import EchoSensor
from .mission_safety import MissionShield
class MissionNearNative(ConflictNativeEnv):
    def reset(self,*,seed=None,options=None):
        obs,info=super().reset(seed=seed,options=options);self.shield=MissionShield(self);return obs,info
class MissionDynamicNative(DynamicNativeEnv):
    def __init__(self,metadata,stage=3,backup=True):
        self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf;super().__init__(metadata,stage)
    @property
    def control_goal(self):return self.goal
    def _observation(self):
        obs=super()._observation()
        if self.echo_sensor is not None:
            boxes=np.concatenate((np.asarray(self.scene['boxes']),[np.array([p-m.half,p+m.half]) for p,m in zip(self.mover_positions,self.movers)]))
            self.echo_frame=self.echo_sensor.measure(self.stamp,self.pos,self.estimated_pos,self.rotation,boxes);self.echo_age=self.stamp-self.echo_frame.stamp
        return obs
    def reset(self,*,seed=None,options=None):
        self.echo_sensor=None;obs,info=super().reset(seed=seed,options=options);self.echo_sensor=EchoSensor(int(seed or 0));self.shield=MissionShield(self);return self._observation(),info
    def step(self,action):
        obs,r,t,tr,info=super().step(action);info.update(backup_mode=self.shield.backup_mode);return obs,r,t,tr,info
    def close(self):
        super().close()
        for topic in ['/neural/odometry','/neural/lidar','/neural/imu','/neural/contacts']+[f'/dynamic/mover_{i}/odometry' for i in range(len(self.movers))]:self.node.unsubscribe(topic)
def generate_mission_world(destination,profile,family,seed):
    if profile=='near':data=generate_conflict_world(destination,family,seed)
    elif profile=='v6':
        data=generate_dynamic_world(destination,family,seed);tree=ET.parse(destination);scan=tree.getroot().find("world/model[@name='drone']//sensor[@name='lidar']/lidar/scan");scan.find('horizontal/samples').text='64';scan.find('vertical/samples').text='13';ET.indent(tree);tree.write(destination,encoding='unicode');data['survey_hold_s']=0.
    else:raise ValueError(profile)
    data['mission_profile']=profile;Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2));return data
