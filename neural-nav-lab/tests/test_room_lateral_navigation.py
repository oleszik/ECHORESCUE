from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_lateral_navigation import lateral_targets,target_programs
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_admission_safety import AdmissionShield


def test_targets_are_small_perpendicular_and_degenerate_source_is_refused():
    p=np.array([4.,5.,2.]);targets=lateral_targets(p,[7.,5.,2.])
    np.testing.assert_allclose(np.linalg.norm(targets-p,axis=1),.14)
    np.testing.assert_allclose((targets-p)@np.array([3.,0.,0.]),0.)
    np.testing.assert_array_equal(targets[:,2],[2.,2.])
    assert lateral_targets(p,p).shape==(0,3)


def test_programs_keep_braking_suffix_and_speed_cap():
    f=MotionForecast([4.,5.,2.],0.,np.empty((0,3)),[],[])
    engine=AdmissionForecast(f);targets=lateral_targets(f.position,[7.,5.,2.])
    plans=target_programs(engine,f.position,np.zeros(3),targets,.1)
    assert plans.shape==(2,18,3)
    assert np.max(np.linalg.norm(plans,axis=2))<=.1+1e-10
    np.testing.assert_array_equal(plans[:,12:],0.)
    r=engine.evaluate(plans,np.zeros(3))
    assert np.all(r.terminal_speed<.15)
    guard=SimpleNamespace(engine=engine,cap=.1,anchor=None)
    assert AdmissionShield.admission(guard,r,plans)[0].all()


def test_retained_unknown_occluded_body_cannot_be_cleared_by_lateral_motion():
    risk=Risk(np.array([6.95,5.,2.]),np.array([.5,.5,.4]),np.zeros(3),0.,True,True)
    f=MotionForecast([4.,5.,2.],0.,np.array([[1.4,0.,0.]]),[risk],[])
    engine=AdmissionForecast(f);plans=target_programs(engine,f.position,np.zeros(3),lateral_targets(f.position,risk.centre),.2)
    result=engine.evaluate(plans,np.zeros(3));guard=SimpleNamespace(engine=engine,cap=.2,anchor=None)
    valid,reserve,_,_=AdmissionShield.admission(guard,result,plans)
    assert not valid.any() and np.all(reserve<1.)
    assert len(f.tracks)==1 and f.unknown_speed==.8


def test_executive_preserves_all_mission_gates_with_only_added_telemetry():
    parent=Path('echorescue_nav/room_interval_mapped.py').read_text()
    expected=parent.replace('from .room_interval_navigation import MapPauseAgent as RefugeAgent','from .room_lateral_navigation import LateralAgent as RefugeAgent').replace('trace.append(dict(','trace.append(dict(lateral_observation=agent.lateral_witness.copy(),')
    assert Path('echorescue_nav/room_lateral_executive.py').read_text()==expected
