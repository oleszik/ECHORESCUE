"""Sensor-history motion evidence must reject static resampling and retain motion."""
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.geometry import directions,raycast,room_boxes
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation,ScanFrame
from echorescue_nav.room_surface_tracking import GapAwareTracker,SurfaceEvidence
from echorescue_nav.room_surface_safety import RoomUncertainShield

def scans(moving=False,seed=10):
 pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
 for i in range(40):
  t=i*.1;p=np.array([5.+.12*np.sin(t),5.+.18*np.sin(t*.7),2.]);rotation=yaw_rotation(.3*np.sin(t*.4))
  body=np.array([[[7.2-.4*t if moving else 7.2,4.6,.2],[7.7-.4*t if moving else 7.7,5.4,2.8]]])
  boxes=np.concatenate([room_boxes([10,10,4]),body]);estimate=pipe.estimate(p,t);f=pipe.scan(t,estimate,rays,raycast(p,rays@rotation.T,boxes),rotation,np.zeros(3))
  yield f,estimate,t-f.stamp

@pytest.mark.parametrize('seed',[10,11,12])
def test_static_compact_body_resampling_is_not_confirmed_motion(seed):
 tracker=GapAwareTracker();novel=0;dynamic=0
 for f,p,age in scans(False,seed):
  tracker.update(f);novel+=len(tracker.evidence.novel);dynamic+=sum(not tracker.is_static(q) for q in tracker.tracks)
 assert novel==0 and dynamic==0

@pytest.mark.parametrize('seed',[10,11,12])
def test_approaching_body_produces_measured_free_space_innovation(seed):
 tracker=GapAwareTracker();novel=0;dynamic=0
 for f,p,age in scans(True,seed):
  tracker.update(f);novel+=len(tracker.evidence.novel);dynamic+=sum(not tracker.is_static(q) for q in tracker.tracks)
 assert novel>=8 and dynamic>=5

def test_one_dropout_ray_cannot_prove_free_space():
 evidence=SurfaceEvidence();p=np.array([5.,5.,2.]);rays=np.tile([1.,0.,0.],(8,1));ranges=np.ones(8)
 evidence.update(ScanFrame(0.,p,rays,ranges,np.zeros(3)))
 evidence.update(ScanFrame(.6,p,rays,np.full(8,.7),np.zeros(3)))
 assert len(evidence.novel)==0 # no vertical/body support

def test_track_independent_escape_and_stale_hold_remain():
 e=SimpleNamespace(frame=ScanFrame(0.,np.array([5.,5.,2.]),np.tile([1.,0.,0.],(8,1)),np.full(8,.3),np.zeros(3)),estimated_pos=np.array([5.,5.,2.]),sensor_age=0.,prediction_acceleration=2.)
 shield=RoomUncertainShield(e);command,_=shield.filter(np.zeros(3),np.zeros(3))
 assert command[0]<-.05 and not shield.certified
 e.sensor_age=.36;command,_=shield.filter(np.zeros(3),np.zeros(3));assert np.linalg.norm(command)==0
