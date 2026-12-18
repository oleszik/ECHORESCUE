from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_return_region_navigation import return_programs
from echorescue_nav.room_return_synthesis_navigation import return_programs as centre_programs
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_admission_safety import AdmissionShield


def engine(risks=()):return AdmissionForecast(MotionForecast([4.,5.,2.],0.,np.empty((0,3)),risks,[]))


def test_original_programmes_are_preserved_and_added_controls_are_bounded():
    e=engine();v=np.array([-.3,0.,0.]);anchor=np.array([4.98,5.,2.])
    plans=return_programs(e,e.base.position,v,anchor,.5)
    assert plans.shape==(88,18,3)
    np.testing.assert_array_equal(plans[:10],centre_programs(e,e.base.position,v,anchor,.5))
    assert np.linalg.norm(plans,axis=2).max()<=.5+1e-10
    np.testing.assert_array_equal(plans[:,12:],0.)


def test_unclipped_offsets_remain_inside_original_anchor_tolerance():
    e=engine();anchor=np.array([4.1,5.,2.]);plans=return_programs(e,e.base.position,np.zeros(3),anchor,.5)
    result=e.evaluate(plans,np.zeros(3));errors=np.linalg.norm(result.positions[10:,-1]-anchor,axis=1)
    np.testing.assert_allclose(np.unique(np.round(errors,8)),[.1,.2,.29])
    assert np.all(errors<.30)
    valid,_,_,_=AdmissionShield.admission(SimpleNamespace(engine=e,cap=.5,anchor=anchor),result,plans)
    assert valid.any()


def test_added_offsets_cannot_clear_protected_unknown_risk():
    q=Risk(np.array([5.4,5.,2.]),np.array([.5,.5,.4]),np.zeros(3),0.,True,True)
    e=engine([q]);anchor=np.array([3.8,5.,2.]);plans=return_programs(e,e.base.position,np.zeros(3),anchor,.5)
    result=e.evaluate(plans,np.zeros(3))
    assert not AdmissionShield.admission(SimpleNamespace(engine=e,cap=.5,anchor=anchor),result,plans)[0].any()
    assert len(e.base.tracks)==1 and e.base.unknown_speed==.8


def test_executive_keeps_mission_logic_and_only_adds_import_and_telemetry():
    source=Path('echorescue_nav/room_interval_mapped.py').read_text()
    source=source.replace('from .room_interval_navigation import MapPauseAgent as RefugeAgent','from .room_return_region_navigation import ReturnRegionAgent as RefugeAgent')
    source=source.replace('trace.append(dict(','trace.append(dict(return_synthesis=agent.return_witness.copy(),lateral_observation=agent.lateral_witness.copy(),')
    assert Path('echorescue_nav/room_return_region_executive.py').read_text()==source
