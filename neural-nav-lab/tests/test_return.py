from types import SimpleNamespace
import pytest
from echorescue_nav.escape_safety import EscapeShield
import numpy as np
from echorescue_nav.return_safety import ReturnShield
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.geometry import directions
from echorescue_nav.dynamic_sensing import Track

def fixture(shield_class=ReturnShield):
    p=np.array([5.,5.,2.]);rays=directions(16,3);f=ScanFrame(1.,p,rays,np.full(len(rays),10.),np.zeros(3));e=SimpleNamespace(frame=f,sensor_age=.1,estimated_pos=p,echo_frame=None,echo_age=np.inf)
    s=shield_class(e);q=Track(np.array([6.8,5.,2.]),np.array([.4,.5,1.6]),np.array([-.5,0.,0.]),1.,8);q.history=[(.4+i*.15,q.centre.copy()) for i in range(5)];s.return_tracker.tracks=[q];s.return_tracker.last_stamp=1.
    return e,s

@pytest.mark.parametrize('shield_class',[ReturnShield,EscapeShield])
def test_returning_measured_actor_triggers_escape_from_stationary_command(shield_class):
    e,s=fixture(shield_class);cmd,_=s.filter(np.zeros(3),np.zeros(3));assert np.linalg.norm(cmd)>.1;assert np.linalg.norm(cmd)<=.5;assert s.return_interventions==1

@pytest.mark.parametrize('shield_class',[ReturnShield,EscapeShield])
def test_short_freshness_hold_does_not_erase_independent_motion_history(shield_class):
    e,s=fixture(shield_class);q=s.return_tracker.tracks[0];e.sensor_age=.4;s.filter(np.zeros(3),np.zeros(3));assert s.return_tracker.tracks[0] is q
    e.sensor_age=.1;cmd,_=s.filter(np.ones(3),np.zeros(3));assert np.array_equal(cmd,np.zeros(3))

@pytest.mark.parametrize('shield_class',[ReturnShield,EscapeShield])
def test_invalid_localization_or_velocity_cannot_trigger_acoustic_escape(shield_class):
    e,s=fixture(shield_class);e.estimated_pos=np.array([np.nan,5.,2.]);cmd,_=s.filter(np.ones(3),np.zeros(3));assert np.array_equal(cmd,np.zeros(3))
    e.estimated_pos=np.array([5.,5.,2.]);cmd,_=s.filter(np.ones(3),np.array([np.nan,0.,0.]));assert np.array_equal(cmd,np.zeros(3))

@pytest.mark.parametrize('shield_class',[ReturnShield,EscapeShield])
def test_long_gap_expires_independent_tracks(shield_class):
    e,s=fixture(shield_class);e.frame=ScanFrame(8.,e.frame.position,e.frame.rays,e.frame.ranges,e.frame.offset);s.filter(np.zeros(3),np.zeros(3));assert not s.return_tracker.tracks
