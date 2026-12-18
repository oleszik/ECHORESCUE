"""Known-boundary regression: a clearance margin must be applied once."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_volume_safety import RoomVolumeShield
from echorescue_nav.room_retreat_safety import RoomRetreatShield

def sensed(height):
 p=np.array([5.,5.,height]);return SimpleNamespace(frame=ScanFrame(0.,p.copy(),np.tile([0.,0.,1.],(8,1)),np.full(8,4.-height),np.zeros(3)),sensor_age=0.,estimated_pos=p,prediction_acceleration=3.)

def test_known_room_ceiling_uses_one_clearance_margin():
 old=RoomRetreatShield(sensed(3.2));old.filter(np.zeros(3),np.zeros(3));assert not old.certified
 new=RoomVolumeShield(sensed(3.2));cmd,_=new.filter(np.zeros(3),np.zeros(3))
 assert np.linalg.norm(cmd)==0 and new.certified and abs(new.last_clearance-.8)<1e-8

def test_true_ceiling_closeness_is_not_certified():
 new=RoomVolumeShield(sensed(3.55));new.filter(np.zeros(3),np.zeros(3));assert not new.certified and new.last_clearance<.65

def test_upward_command_is_vetoed_before_ceiling_bound():
 new=RoomVolumeShield(sensed(3.2));cmd,_=new.filter([0.,0.,.5],np.zeros(3))
 assert cmd[2]<=0. and new.certified and new.last_clearance>=.65
