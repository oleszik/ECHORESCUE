from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_return_synthesis_navigation import return_programs
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_admission_safety import AdmissionShield


def engine(risks=()):return AdmissionForecast(MotionForecast([4.,5.,2.],0.,np.empty((0,3)),risks,[]))


def test_programmes_have_bounded_controls_and_original_braking_suffix():
    e=engine();v=np.array([-.3,0.,0.]);anchor=np.array([4.98,5.,2.])
    plans=return_programs(e,e.base.position,v,anchor,.5)
    assert plans.shape==(10,18,3) and np.isfinite(plans).all()
    assert np.linalg.norm(plans,axis=2).max()<=.5+1e-10
    np.testing.assert_array_equal(plans[:,12:],0.)
    result=e.evaluate(plans,v)
    errors=np.linalg.norm(result.positions[:,-1]-anchor,axis=1)
    assert errors.min()<errors[0]-.01
    valid,_,_,_=AdmissionShield.admission(SimpleNamespace(engine=e,cap=.5,anchor=anchor),result,plans)
    assert valid.any()


def test_constant_input_endpoint_solution_matches_unclipped_plant():
    e=engine();anchor=np.array([4.3,5.1,2.1]);v=np.array([.05,-.03,.01])
    plans=return_programs(e,e.base.position,v,anchor,.5)
    result=e.evaluate(plans,v)
    np.testing.assert_allclose(result.positions[-1,-1],anchor,atol=1e-12)


def test_more_candidates_cannot_grant_admission_for_unprotected_return():
    risk=Risk(np.array([5.4,5.,2.]),np.array([.5,.5,.4]),np.zeros(3),0.,True,True)
    e=engine([risk]);anchor=np.array([3.8,5.,2.]);plans=return_programs(e,e.base.position,np.zeros(3),anchor,.5)
    result=e.evaluate(plans,np.zeros(3))
    valid,_,_,_=AdmissionShield.admission(SimpleNamespace(engine=e,cap=.5,anchor=anchor),result,plans)
    assert not valid.any()
    assert e.base.unknown_speed==.8 and len(e.base.tracks)==1


def test_executive_preserves_frozen_mission_gates_with_telemetry_only():
    source=Path('echorescue_nav/room_interval_mapped.py').read_text()
    source=source.replace('from .room_interval_navigation import MapPauseAgent as RefugeAgent','from .room_return_synthesis_navigation import ReturnSynthesisAgent as RefugeAgent')
    source=source.replace('trace.append(dict(','trace.append(dict(return_synthesis=agent.return_witness.copy(),lateral_observation=agent.lateral_witness.copy(),')
    assert Path('echorescue_nav/room_return_synthesis_executive.py').read_text()==source
