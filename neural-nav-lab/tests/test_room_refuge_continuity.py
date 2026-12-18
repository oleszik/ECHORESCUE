import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_refuge_continuity import return_certificate,witness,same_witness


def engine(tracks=(),points=None):
    return AdmissionForecast(MotionForecast(np.array([5.,5.,2.]),0.,np.empty((0,3)) if points is None else points,tracks,[],3.,.8))


def test_open_space_allows_return_to_measured_anchor():
    e=engine();r=return_certificate(e,[[.5,0,0],[0,0,0]],np.zeros(3),[5,5,2],.5)
    assert r['passed'].all() and (r['anchor_error']<=.3).all()


def test_missing_anchor_cannot_invent_measured_refuge():
    assert not return_certificate(engine(),[[0,0,0]],np.zeros(3),None,.5)['passed'][0]


def test_extra_blind_margin_preserves_unknown_motion_growth():
    q=Risk(np.array([8.3,5.,2.]),np.array([.5,.5,.5]),np.zeros(3),0.,True,False);e=engine([q])
    plain=return_certificate(e,[[0,0,0]],np.zeros(3),[5,5,2],.5,margin=0.)
    buffered=return_certificate(e,[[0,0,0]],np.zeros(3),[5,5,2],.5)
    assert plain['passed'][0] and not buffered['passed'][0]
    assert buffered['extension'][0]<plain['extension'][0] and e.base.unknown_speed==.8


def test_raw_obstacle_is_never_removed_for_return_route():
    e=engine(points=np.array([[0.,0.,0.]]))
    assert not return_certificate(e,[[0,0,0]],np.zeros(3),[5,5,2],.5)['passed'][0]


def test_independent_witness_detects_tampering():
    a=witness(engine(),[0,0,0],np.zeros(3),[5,5,2],.5);b=dict(a)
    assert same_witness(a,b)
    b['extension_m']+=.01
    assert not same_witness(a,b)


def test_guard_selects_only_measured_refuge_and_prioritizes_early_retreat():
    from types import SimpleNamespace
    from echorescue_nav.geometry import directions,raycast,room_boxes
    from echorescue_nav.robust_sensing import ScanFrame
    from echorescue_nav.room_static_prior import StaticPrior
    from echorescue_nav.room_continuity_safety import ContinuityShield
    boxes=room_boxes([10,10,4]);rays=directions(128,13);owner=SimpleNamespace(sensor_age=0.,prediction_acceleration=3.,proposed_control_plan=None)
    prior=StaticPrior('test','test',boxes);guard=ContinuityShield(owner,prior)
    visited=[np.array([5.,5.,2.]),np.array([5.5,5.,1.7])]
    for stamp,p in enumerate(visited):
        owner.estimated_pos=p;owner.frame=ScanFrame(stamp=float(stamp),position=p,offset=np.zeros(3),rays=rays,ranges=raycast(p,rays,boxes));guard.observe(np.zeros(3))
    assert guard.reserve_retreat
    np.testing.assert_array_equal(guard.anchor,visited[0])
    assert any(np.array_equal(guard.anchor,p) for p in visited)


def test_new_admission_cannot_relax_existing_gate():
    from types import SimpleNamespace
    from echorescue_nav.room_continuity_safety import ContinuityShield
    from echorescue_nav.room_interval_safety import MappedShield
    from unittest.mock import patch
    e=engine();guard=ContinuityShield.__new__(ContinuityShield);guard.engine=e;guard.anchor=np.array([5.,5.,2.]);guard.cap=.5;guard._continuity_velocity=np.zeros(3)
    plans=np.zeros((2,18,3));result=e.evaluate(plans,np.zeros(3))
    inherited=(np.array([False,True]),np.array([.5,1.]),np.array([.1,.1]),np.array(['new_refuge','return_to_refuge']))
    with patch.object(MappedShield,'admission',return_value=inherited):
        valid,reserve,error,kind=guard.admission(result,plans)
    assert valid.tolist()==[False,True]
    np.testing.assert_array_equal(reserve,inherited[1])


def test_finite_certificate_does_not_cover_newly_observed_risk():
    first=witness(engine(),[0,0,0],np.zeros(3),[5,5,2],.5)
    q=Risk(np.array([6.,5.,2.]),np.array([.5,.5,.5]),np.zeros(3),0.,True,False)
    next_observation=witness(engine([q]),[0,0,0],np.zeros(3),[5,5,2],.5)
    assert first['passed'] and not next_observation['passed']
