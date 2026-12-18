from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_raw_caution import find_cue
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_raw_caution_navigation import RawCautionAgent

BOXES=np.array([[[7.,0.,0.],[7.2,10.,4.]]])


def frame(ranges,stamp=0.):
    rays=np.tile([1.,0.,0.],(len(ranges),1))
    return ScanFrame(stamp,np.array([4.,5.,2.]),rays,np.array(ranges),np.zeros(3))


def cue(f,**kwargs):return find_cue(f,kwargs.get('now',0.),np.array([4.,5.,2.]),np.array([7.,5.,2.]),BOXES,np.zeros(3),kwargs.get('ready',True))


def test_delivered_foreground_return_can_warn_without_a_track():
    r=cue(frame([3.,2.939,10.]))
    assert r['count']==1 and r['selected_index']==1 and r['residual_m']<-.06
    assert 'retired' not in r and 'admitted' not in r


def test_dropout_stale_future_unregistered_and_behind_route_are_ignored():
    assert not cue(frame([10.]))['count']
    assert not cue(frame([2.9]),now=.36)['count']
    assert not cue(frame([2.9],stamp=.1))['count']
    assert not cue(frame([2.9]),ready=False)['count']
    assert not find_cue(frame([2.9]),0.,np.array([4.,5.,2.]),np.array([3.,5.,2.]),BOXES,np.zeros(3))['count']


def test_original_inputs_unchanged_and_no_cue_cannot_override_parent(monkeypatch):
    from echorescue_nav.room_return_region_navigation import ReturnRegionAgent
    f=frame([3.]);before=f.ranges.copy();parent_plan=np.zeros((18,3))
    monkeypatch.setattr(ReturnRegionAgent,'search',lambda *args:(parent_plan,.1))
    a=RawCautionAgent.__new__(RawCautionAgent)
    a.advisory=SimpleNamespace(forecast=SimpleNamespace(now=0.),static_prior=SimpleNamespace(boxes=BOXES),map_observation=SimpleNamespace(bias=np.zeros(3),ready=True))
    a.sensor_view=SimpleNamespace(frame=f);a.caution_source=None;a.caution_until=-np.inf;a.caution_attempts={}
    plan,progress=a.search(np.array([4.,5.,2.]),np.zeros(3),np.array([7.,5.,2.]),np.array([7.,5.,2.]),.5)
    assert plan is parent_plan and progress==.1
    np.testing.assert_array_equal(f.ranges,before)


def test_executive_preserves_frozen_mission_gates_with_telemetry_only():
    source=Path('echorescue_nav/room_interval_mapped.py').read_text()
    source=source.replace('from .room_interval_navigation import MapPauseAgent as RefugeAgent','from .room_raw_caution_navigation import RawCautionAgent as RefugeAgent')
    source=source.replace('trace.append(dict(','trace.append(dict(raw_caution=agent.caution_witness.copy(),return_synthesis=agent.return_witness.copy(),lateral_observation=agent.lateral_witness.copy(),')
    assert Path('echorescue_nav/room_raw_caution_executive.py').read_text()==source


def test_original_admission_rejection_cannot_be_overridden_by_raw_cue(monkeypatch):
    from echorescue_nav.room_return_region_navigation import ReturnRegionAgent
    from echorescue_nav.room_motion_forecast import MotionForecast
    from echorescue_nav.room_admission_forecast import AdmissionForecast
    f=frame([2.939]);parent_plan=np.zeros((18,3))
    monkeypatch.setattr(ReturnRegionAgent,'search',lambda *args:(parent_plan,.1))
    forecast=MotionForecast([4.,5.,2.],0.,np.empty((0,3)),[],[])
    a=RawCautionAgent.__new__(RawCautionAgent)
    a.advisory=SimpleNamespace(forecast=forecast,engine=AdmissionForecast(forecast),static_prior=SimpleNamespace(boxes=BOXES),map_observation=SimpleNamespace(bias=np.zeros(3),ready=True),refuges=np.array([[3.5,5.,2.]]),admission=lambda result,plans:(np.zeros(len(plans),bool),None,None,None),reserve_mask=lambda valid,plans:valid)
    a.sensor_view=SimpleNamespace(frame=f);a.caution_source=None;a.caution_until=-np.inf;a.caution_attempts={};a.search_nodes=0
    a.observed=lambda points,origin:np.ones(len(points),bool)
    plan,progress=a.search(np.array([4.,5.,2.]),np.zeros(3),np.array([7.,5.,2.]),np.array([7.,5.,2.]),.5)
    assert plan is parent_plan and progress==.1
    assert a.caution_witness['status']=='not_admissible' and a.caution_witness['admissible_count']==0
    assert len(forecast.tracks)==0
