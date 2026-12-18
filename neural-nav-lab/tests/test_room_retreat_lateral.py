"""Independent lateral escape checks added without modifying frozen candidate."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.room_retreat_safety import RoomRetreatShield

def encounter(wall=False):
 p=np.array([5.,5.,2.]);rays=np.tile([1.,0.,0.],(8,1));ranges=np.full(8,3.)
 if wall:rays=np.vstack((rays,np.tile([0.,1.,0.],(8,1))));ranges=np.r_[ranges,np.full(8,.75)]
 e=SimpleNamespace(frame=ScanFrame(0.,p.copy(),rays,ranges,np.zeros(3)),sensor_age=0.,estimated_pos=p,prediction_acceleration=3.)
 s=RoomRetreatShield(e);s.tracker.last_stamp=0.;v=np.array([-.4,0.,0.]);q=Track(np.array([7.4,5.,2.]),np.array([.3,.3,1.]),v,0.,10)
 q.history=[(-dt,q.centre-v*dt) for dt in np.arange(9,-1,-1)*.1];s.tracker.tracks=[q]
 return s

def test_early_escape_clears_the_travel_direction_laterally():
 s=encounter();cmd,_=s.filter([0.,0.,0.],np.zeros(3))
 assert abs(cmd[1])>.1 and s.certified and s.last_clearance>=.65 and np.linalg.norm(cmd)<=.5

def test_lateral_preference_cannot_override_a_measured_wall():
 s=encounter(wall=True);cmd,_=s.filter([0.,0.,0.],np.zeros(3))
 assert cmd[1]<-.1 and s.certified and s.last_clearance>=.65
