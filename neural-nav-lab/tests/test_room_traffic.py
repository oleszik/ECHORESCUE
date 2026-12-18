"""Independent safety, real trajectory challenge and acceptance regression checks."""
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.dynamic_scenes import moving_collision
from echorescue_nav.room_traffic_safety import RoomTrafficShield
from echorescue_nav.room_traffic_world import layout,generate_world,evaluation_boxes
from echorescue_nav.geometry import swept_collision

def sensed(distance=3.):
 p=np.array([5.,5.,2.]);return SimpleNamespace(frame=ScanFrame(0.,p.copy(),np.tile([1.,0.,0.],(8,1)),np.full(8,distance),np.zeros(3)),sensor_age=0.,estimated_pos=p,prediction_acceleration=3.)

def test_guard_predicts_incoming_measured_track_without_truth_or_goal():
 e=sensed();s=RoomTrafficShield(e);s.tracker.last_stamp=0.
 # No simulator model, goal, map or motion schedule exists in this interface.
 s.tracker.tracks=[Track(np.array([6.7,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0,0]),0.,8)]
 cmd,_=s.filter([.5,0,0],np.zeros(3))
 assert cmd[0]<.5 and np.linalg.norm(cmd)<=.5 and s.track_count==1 and s.motion_vetoes==1
 assert s.certified and s.last_clearance>=.65

def test_stationary_wall_retains_hard_clearance():
 e=sensed(.7);s=RoomTrafficShield(e);command,_=s.filter([.5,0,0],np.zeros(3))
 assert command[0]<=1e-8 and s.last_clearance>=.65 and s.certified

def test_sensor_loss_holds_and_requires_three_distinct_reacquisition_frames():
 e=sensed(10.);s=RoomTrafficShield(e)
 assert np.linalg.norm(s.filter([.5,0,0],np.zeros(3))[0])==0
 for stamp in [.1,.2]:
  e.frame.stamp=stamp;e.frame.ranges[:]=3.
  assert np.linalg.norm(s.filter([.5,0,0],np.zeros(3))[0])==0
 e.frame.stamp=.3;assert np.linalg.norm(s.filter([.5,0,0],np.zeros(3))[0])<=.15+1e-8
 e.sensor_age=.36;assert np.linalg.norm(s.filter([.5,0,0],np.zeros(3))[0])==0

@pytest.mark.parametrize('bad',['position','command','velocity'])
def test_invalid_inputs_cannot_bypass_guard(bad):
 e=sensed();v=np.zeros(3);cmd=np.array([.5,0,0]);s=RoomTrafficShield(e)
 if bad=='position':e.estimated_pos[:]=np.nan
 elif bad=='command':cmd[:]=np.nan
 else:v[:]=np.nan
 assert np.linalg.norm(s.filter(cmd,v)[0])==0

@pytest.mark.parametrize('seed',range(31000000000,31000000004))
def test_occupants_cross_inspection_routes_without_intersecting_static_scene(seed):
 from echorescue_nav.dynamic_scenes import Mover
 data=layout(seed);boxes=np.array(data['boxes']);movers=[Mover.from_dict(d) for d in data['movers']]
 for m in movers:
  assert np.linalg.norm(m.amplitude*m.omega)<=.4081
  assert all(not swept_collision(m.position(t),m.position(t),boxes,.36) for t in np.linspace(0,2*np.pi/m.omega,201))
 # A stationary drone on a nominal inspection point is hit during a full cycle.
 p=np.array([8.45,5.,2.]);m=movers[1]
 assert any(moving_collision(p,p,[m],t,t+.1) for t in np.arange(0,2*np.pi/m.omega,.1))

def test_native_world_has_real_solids_velocity_control_and_odometry(tmp_path):
 import xml.etree.ElementTree as ET
 p=tmp_path/'traffic.sdf';generate_world(p,31000000000);world=ET.parse(p).getroot().find('world')
 for i in range(2):
  m=world.find(f"model[@name='mover_{i}']");assert m.find('link/collision') is not None
  assert m.find('static') is None or m.find('static').text!='true'
  assert len(m.findall('plugin'))==2

def test_traffic_map_expires_vacated_occupancy_without_permanent_wall_promotion():
 from echorescue_nav.room_traffic import TrafficPlanner
 p=TrafficPlanner();rays=np.tile([1.,0.,0.],(8,1));position=np.array([2.,5.,2.])
 p.frame=ScanFrame(0.,position,rays,np.full(8,2.),np.zeros(3));p.update(position,rays,p.frame.ranges)
 hit=tuple(p.cell([4.,5.,2.]));assert p.occupied[hit]
 p.frame=ScanFrame(.7,position,rays,np.full(8,3.),np.zeros(3));p.update(position,rays,p.frame.ranges)
 assert not p.occupied[hit] and p.occupied[tuple(p.cell([5.,5.,2.]))]
 assert not p.structure.any()

def test_traffic_wait_is_bounded_and_does_not_skip_during_short_obstruction():
 from echorescue_nav.room_traffic import TrafficProgressWatch
 w=TrafficProgressWatch();p=np.array([2.,2.,2.]);g=np.array([5.,2.,2.])
 for step in range(200):assert not w.stalled(step,p,g)
 assert w.stalled(200,p,g)

def test_evaluator_uses_dynamic_boxes_at_scan_time():
 from echorescue_nav.dynamic_scenes import Mover
 data=layout(31000000000);movers=[Mover.from_dict(d) for d in data['movers']]
 e=SimpleNamespace(dynamic_scene=SimpleNamespace(boxes=np.array(data['boxes']),movers=movers),steps=30,dt=.1)
 boxes=evaluation_boxes(e,.5)
 assert np.allclose(boxes[-1],movers[-1].box(.5))
 assert not np.allclose(boxes[-1],movers[-1].box(3.))
