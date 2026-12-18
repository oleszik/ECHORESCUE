from types import SimpleNamespace
import numpy as np
from echorescue_nav.mission_safety import MissionShield
from echorescue_nav.evasive_safety import EvasiveShield
from echorescue_nav.geometry import directions
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import Track

def fixture(cls):
    p=np.array([5.,5.,2.]);r=directions(16,3);f=ScanFrame(1.,p,r,np.full(len(r),10.),np.zeros(3));e=SimpleNamespace(frame=f,sensor_age=.1,estimated_pos=p,echo_frame=None,echo_age=np.inf)
    s=cls(e);q=Track(np.array([5.,6.9,2.]),np.array([.4,.5,1.6]),np.array([.5,0.,0.]),1.,8);q.history=[(.4+i*.15,q.centre.copy()) for i in range(5)];s.return_tracker.tracks=[q];s.return_tracker.last_stamp=1.;return e,s

def test_requested_progress_is_preferred_only_when_safe():
    e,s=fixture(MissionShield);command,_=s.filter(np.array([.5,0.,0.]),np.zeros(3));assert np.allclose(command,[.5,0,0]);assert s.emergency_mode=='lidar_emergency'

def test_reacquisition_evasion_matches_preserved_v14():
    commands=[]
    for cls in [EvasiveShield,MissionShield]:
        e,s=fixture(cls);s.gate.waiting=True;s.gate.last_stamp=0.;command,_=s.filter(np.array([.5,0.,0.]),np.zeros(3));assert s.gate.mode=='reacquire';commands.append(command)
    assert np.allclose(*commands)

def test_no_progress_authority_when_both_modalities_are_stale():
    e,s=fixture(MissionShield);e.sensor_age=.5;command,_=s.filter(np.ones(3),np.zeros(3));assert np.array_equal(command,np.zeros(3))

def test_invalid_localization_stops_even_with_requested_progress():
    e,s=fixture(MissionShield);e.estimated_pos[0]=np.nan;command,_=s.filter(np.ones(3),np.zeros(3));assert np.array_equal(command,np.zeros(3))

def test_safe_wait_beats_motion_into_crossing_traffic_in_narrow_corridor():
    e,s=fixture(MissionShield)
    points=np.array([[x,y,0.] for x in np.linspace(-1,2,61) for y in [-.6,.6]])
    distances=np.linalg.norm(points,axis=1);e.frame=ScanFrame(1.,e.estimated_pos,points/distances[:,None],distances,np.zeros(3))
    q=s.return_tracker.tracks[0];q.centre=np.array([6.3,5.9,2.]);q.velocity=np.array([0.,-.5,0.]);q.history=[(.4+i*.15,q.centre.copy()) for i in range(5)]
    cmd,_=s.filter(np.array([.5,0.,0.]),np.zeros(3));assert np.linalg.norm(cmd)<.05

def test_unfinished_or_failed_release_cannot_load(monkeypatch,tmp_path):
    import json,pytest
    from echorescue_nav import mission_model
    monkeypatch.setattr(mission_model,'verify_frozen',lambda:{})
    with pytest.raises(ValueError,match='incomplete'):mission_model.load_mission(tmp_path)
    p=tmp_path/'experiments/simulation_release_1/verdict.json';p.parent.mkdir(parents=True);p.write_text(json.dumps(dict(status='failed_simulation_release_gates')))
    with pytest.raises(ValueError,match='failed'):mission_model.load_mission(tmp_path)
