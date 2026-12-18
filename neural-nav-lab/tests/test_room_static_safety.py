from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_safety import RoomStaticShield

def env(distance=.8):
 p=np.array([2.,2.,2.]);frame=ScanFrame(0.,p.copy(),np.tile([1.,0.,0.],(8,1)),np.full(8,distance),np.zeros(3))
 return SimpleNamespace(frame=frame,sensor_age=0.,estimated_pos=p,prediction_acceleration=3.)

def test_static_scope_must_be_declared():
 with pytest.raises(ValueError):RoomStaticShield(env())

def test_guard_needs_no_route_goal_or_simulator_geometry_and_vetoes_collision():
 e=env();s=RoomStaticShield(e,static_scene=True);before=e.frame.ranges.copy();command,_=s.filter([.5,0,0],np.zeros(3))
 assert command[0]<.5 and np.linalg.norm(command)<=.5 and s.certified
 assert s.last_clearance>=.65 and np.array_equal(e.frame.ranges,before)

def test_unknown_returns_and_stale_frames_hold_then_reacquire_conservatively():
 e=env(10.);s=RoomStaticShield(e,static_scene=True)
 assert np.array_equal(s.filter([.5,0,0],np.zeros(3))[0],np.zeros(3))
 for i in [1,2]:
  e.frame.stamp=i*.1;e.frame.ranges[:]=3.
  assert np.array_equal(s.filter([.5,0,0],np.zeros(3))[0],np.zeros(3))
 e.frame.stamp=.3;cmd,_=s.filter([.5,0,0],np.zeros(3));assert np.linalg.norm(cmd)<=.15+1e-8
 e.sensor_age=.36;assert np.array_equal(s.filter([.5,0,0],np.zeros(3))[0],np.zeros(3))

def test_emergency_retreat_respects_hard_clearance():
 e=env(.7);s=RoomStaticShield(e,static_scene=True);cmd,_=s.filter([.5,0,0],np.zeros(3))
 assert cmd[0]<=1e-8 and s.last_clearance>=.65 and np.linalg.norm(cmd)<=.5 and s.certified

def test_nonfinite_localization_velocity_or_command_cannot_move():
 for field in ['position','velocity','command']:
  e=env(3.);s=RoomStaticShield(e,static_scene=True);v=np.zeros(3);cmd=np.array([.5,0,0])
  if field=='position':e.estimated_pos[0]=np.nan
  elif field=='velocity':v[0]=np.nan
  else:cmd[0]=np.nan
  assert np.array_equal(s.filter(cmd,v)[0],np.zeros(3))
