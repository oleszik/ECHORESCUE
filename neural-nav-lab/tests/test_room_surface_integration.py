import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import MotionTracker as PreviousTracker
from echorescue_nav.room_surface_tracking import GapAwareTracker as MotionTracker

def test_nearby_vertical_objects_do_not_merge_into_one_wide_track():
 origin=np.array([5.,2.,2.]);points=np.array([[x,4.75,z] for start in [4.8,5.8] for x in np.linspace(start,start+.4,5) for z in np.linspace(.8,2.6,10)])
 delta=points-origin;ranges=np.linalg.norm(delta,axis=1);frame=ScanFrame(0.,origin,delta/ranges[:,None],ranges,np.zeros(3))
 previous=PreviousTracker();previous.update(frame);new=MotionTracker();new.update(frame)
 assert len(previous.tracks)==1 and len(new.tracks)==2
 assert all(max(q.half[:2])<=.3 for q in new.tracks)

def test_sensor_density_changes_sensing_without_changing_scene_or_policy_shape(tmp_path):
 import xml.etree.ElementTree as ET
 from echorescue_nav.room_uncertain_world import generate_world,make_env
 from echorescue_nav.room_traffic_world import layout
 path=tmp_path/'dense.sdf';data=generate_world(path,34010001000)
 assert data['boxes']==layout(34010001000)['boxes'] and data['movers']==layout(34010001000)['movers']
 assert ET.parse(path).find("world/model[@name='drone']//sensor[@name='lidar']/lidar/scan/horizontal/samples").text=='128'
 env=make_env()
 try:
  obs,_=env.reset(seed=34010000000);assert obs.shape==(129,) and len(env.frame.rays)==1666
 finally:env.close()


def test_navigation_and_guard_use_separate_tracker_instances():
 from types import SimpleNamespace
 from echorescue_nav.room_surface_navigation import UncertainAgent
 from echorescue_nav.room_surface_safety import RoomUncertainShield
 a=UncertainAgent(None);s=RoomUncertainShield(SimpleNamespace())
 assert type(a.planner.tracker) is type(s.tracker) and a.planner.tracker is not s.tracker
