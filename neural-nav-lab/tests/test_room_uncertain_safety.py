"""Track-independent emergency and measured uncertainty regression checks."""
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.room_uncertain_safety import RoomUncertainShield

def sensed(distance=3.,acceleration=3.):
 p=np.array([5.,5.,2.]);return SimpleNamespace(frame=ScanFrame(0.,p.copy(),np.tile([1.,0.,0.],(8,1)),np.full(8,distance),np.zeros(3)),sensor_age=0.,estimated_pos=p,prediction_acceleration=acceleration)

@pytest.mark.parametrize('acceleration',[2.,3.])
def test_known_unsafe_hover_escapes_without_any_confirmed_track(acceleration):
 e=sensed(.3,acceleration);s=RoomUncertainShield(e);s.tracker.last_stamp=0.;cmd,_=s.filter(np.zeros(3),np.zeros(3))
 assert s.confirmed_count==0 and s.track_count==0 and cmd[0]<-.05
 assert s.last_clearance>s.hold_clearance and not s.certified and s.unclassified_escapes==1

def seed_unconfirmed_approach(e,s):
 s.tracker.last_stamp=0.;s.filter(np.zeros(3),np.zeros(3))
 e.frame.stamp=.3;e.frame.ranges[:]=1.8;s.tracker.last_stamp=.3
 s.tracker.tracks=[Track(np.array([7.3,5.,2.]),np.array([.3,.3,1.]),np.zeros(3),.3,1)]
 return s.filter(np.zeros(3),np.zeros(3))[0]

def test_novel_unconfirmed_approach_can_trigger_early_bounded_retreat():
 e=sensed(2.5);s=RoomUncertainShield(e);cmd=seed_unconfirmed_approach(e,s)
 assert s.confirmed_count==0 and s.uncertain_count==1 and np.linalg.norm(cmd)>.05
 assert s.certified and s.last_clearance>=.65

def test_uncertain_occupancy_survives_short_detection_loss_then_expires():
 e=sensed(2.5);s=RoomUncertainShield(e);seed_unconfirmed_approach(e,s)
 e.frame.stamp=.5;s.tracker.last_stamp=.5;s.tracker.tracks=[]
 s.filter(np.zeros(3),np.zeros(3));assert s.retained_count==1 and s.uncertain_count==1
 e.frame.stamp=1.3;s.tracker.last_stamp=1.3;s.filter(np.zeros(3),np.zeros(3));assert s.retained_count==0

def test_new_approaching_returns_trigger_escape_even_if_clustering_finds_no_track():
 e=sensed(2.5);s=RoomUncertainShield(e);s.tracker.last_stamp=0.;s.filter(np.zeros(3),np.zeros(3))
 e.frame.stamp=.3;e.frame.ranges[:]=1.2;s.tracker.last_stamp=.3;s.tracker.tracks=[]
 cmd,_=s.filter(np.zeros(3),np.zeros(3))
 assert s.track_count==0 and s.cloud_approach_events==1 and cmd[0]<-.05
 assert s.unclassified_escapes>=1

def test_ego_motion_does_not_make_a_registered_static_surface_approach():
 e=sensed(2.5);s=RoomUncertainShield(e);s.tracker.last_stamp=0.;s.filter(np.zeros(3),np.zeros(3))
 e.estimated_pos[0]+=.3;e.frame.position=e.estimated_pos.copy();e.frame.stamp=.3;e.frame.ranges[:]=2.2;s.tracker.last_stamp=.3
 s.filter(np.zeros(3),np.zeros(3));assert s.cloud_approach_events==0

def test_stable_measured_history_does_not_remain_unknown_forever():
 e=sensed();s=RoomUncertainShield(e);s.tracker.last_stamp=0.;q=Track(np.array([7.4,5.,2.]),np.array([.3,.3,1.]),np.zeros(3),0.,10)
 q.history=[(-dt,q.centre.copy()) for dt in np.arange(9,-1,-1)*.1];s.tracker.tracks=[q]
 s.filter(np.zeros(3),np.zeros(3));assert s.uncertain_count==0

def test_missing_or_stale_sensing_cannot_authorize_blind_motion():
 e=sensed();s=RoomUncertainShield(e);e.sensor_age=.36
 cmd,_=s.filter([.5,0,0],np.zeros(3));assert np.linalg.norm(cmd)==0 and not s.certified


def test_stationary_anchor_cannot_walk_with_a_later_moving_object():
 e=sensed();s=RoomUncertainShield(e);q=Track(np.array([7.4,5.,2.]),np.array([.3,.3,1.]),np.zeros(3),0.,10)
 q.history=[(-dt,q.centre.copy()) for dt in np.arange(9,-1,-1)*.1];s.tracker.last_stamp=0.;s.tracker.tracks=[q];s.filter(np.zeros(3),np.zeros(3))
 for stamp,x in [(.2,7.2),(.4,7.0)]:
  e.frame.stamp=stamp;s.tracker.last_stamp=stamp;q=Track(np.array([x,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0.,0.]),stamp,10)
  q.history=[(stamp-dt,q.centre-q.velocity*dt) for dt in np.arange(9,-1,-1)*.1];s.tracker.tracks=[q];s.filter(np.zeros(3),np.zeros(3))
 assert s.confirmed_count==1
 assert abs(s.static_memory[0].centre[0]-7.4)<1e-8

def test_registered_static_plane_resampling_does_not_trigger_closing_hazard():
 e=sensed();angles=np.linspace(-.2,.2,16);rays=np.c_[np.cos(angles),np.sin(angles),np.zeros(16)]
 e.frame.rays=rays;e.frame.ranges=2./rays[:,0];s=RoomUncertainShield(e);s.tracker.last_stamp=0.;s.filter(np.zeros(3),np.zeros(3))
 e.estimated_pos+=np.array([.2,.1,0.]);e.frame.position=e.estimated_pos.copy();e.frame.stamp=.3;e.frame.ranges=1.8/rays[:,0];s.tracker.last_stamp=.3;s.tracker.tracks=[]
 s.filter(np.zeros(3),np.zeros(3));assert s.cloud_approach_events==0


def test_first_view_of_long_wall_does_not_become_a_growing_actor_hazard():
 p=np.array([5.,5.,2.]);points=np.array([[x,y,z] for x in [8.] for y in np.linspace(2.,8.,25) for z in np.linspace(.8,3.2,10)])
 def frame(stamp,points):
  delta=points-p;distance=np.linalg.norm(delta,axis=1);return ScanFrame(stamp,p.copy(),delta/distance[:,None],distance,np.zeros(3))
 e=SimpleNamespace(frame=frame(0.,points),sensor_age=0.,estimated_pos=p,prediction_acceleration=3.);s=RoomUncertainShield(e);s.filter(np.zeros(3),np.zeros(3))
 points[:,0]=6.5;e.frame=frame(.3,points);s.filter(np.zeros(3),np.zeros(3))
 assert s.tracker.segments and s.cloud_approach_events==0 and s.certified
