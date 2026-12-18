"""Independent safety, real trajectory challenge and acceptance regression checks."""
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.dynamic_scenes import moving_collision
from echorescue_nav.room_associated_safety import AssociatedShield as RoomTrafficShield
from echorescue_nav.room_traffic_world import layout,generate_world,evaluation_boxes
from echorescue_nav.geometry import swept_collision

def tracked(centre,half,velocity,stamp,count):
 q=Track(centre,half,velocity,stamp,count)
 q.surface_motion=True # fixture supplies a track already backed by measured surface evidence
 q.history=[(stamp-dt,centre-velocity*dt) for dt in np.arange(9,-1,-1)*.1]
 return q

def sensed(distance=3.):
 p=np.array([5.,5.,2.]);return SimpleNamespace(frame=ScanFrame(0.,p.copy(),np.tile([1.,0.,0.],(8,1)),np.full(8,distance),np.zeros(3)),sensor_age=0.,estimated_pos=p,prediction_acceleration=3.)

def test_guard_predicts_incoming_measured_track_without_truth_or_goal():
 e=sensed();s=RoomTrafficShield(e);s.tracker.last_stamp=0.
 # No simulator model, goal, map or motion schedule exists in this interface.
 s.tracker.tracks=[tracked(np.array([6.7,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0,0]),0.,8)]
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



def test_anticipatory_retreat_starts_before_hard_floor_is_violated():
 e=sensed();s=RoomTrafficShield(e);s.tracker.last_stamp=0.
 s.tracker.tracks=[tracked(np.array([7.4,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0,0]),0.,8)]
 cmd,_=s.filter([0.,0.,0.],np.zeros(3))
 assert .65<s.hold_clearance<1.05
 assert np.linalg.norm(cmd)>.05 and s.anticipatory_retreats==1
 assert s.certified and s.last_clearance>=.65

def test_known_unsafe_hold_cannot_receive_a_clearance_certificate():
 e=sensed();s=RoomTrafficShield(e);s.tracker.last_stamp=0.
 s.tracker.tracks=[tracked(np.array([5.4,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0,0]),0.,8)]
 cmd,_=s.filter([0.,0.,0.],np.zeros(3))
 assert s.hold_clearance<.65 and s.last_clearance<.65
 assert not s.certified and s.unavoidable==1

def test_stale_hold_does_not_inherit_last_clearance_certificate():
 e=sensed();s=RoomTrafficShield(e);s.filter([.5,0,0],np.zeros(3));assert s.certified
 e.sensor_age=.36;cmd,_=s.filter([.5,0,0],np.zeros(3))
 assert np.linalg.norm(cmd)==0 and not s.certified and np.isnan(s.last_clearance)


def test_jitter_or_short_history_cannot_trigger_confirmed_motion():
 from echorescue_nav.room_surface_safety import confirmed_motion
 q=tracked(np.array([6.,5.,2.]),np.ones(3)*.3,np.array([-.4,0.,0.]),0.,10)
 assert confirmed_motion(q)
 q.surface_motion=True # fixture supplies a track already backed by measured surface evidence
 q.history=[(i*.1,np.array([6.+(-1)**i*.08,5.,2.])) for i in range(10)]
 assert not confirmed_motion(q)
 q.history=q.history[-4:];assert not confirmed_motion(q)
