"""Numerical equivalence and independent early-admission regressions."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_timed_forecast import TimedForecast
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_admission_safety import AdmissionShield
from test_room_timed import sensed


def retained():
    s=json.loads(Path('experiments/room_timed_development_1/first_failure_snapshot.json').read_text())
    return s,MotionForecast(s['position'],s['now'],np.array(s['points']),[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in s['risks']],[(q['stamp'],np.array(q['points'])) for q in s['hazards']],s['acceleration'])


def test_batched_bounds_match_original_with_all_retained_risk_sources():
    s,f=retained();rng=np.random.default_rng(815);plans=rng.uniform(-.25,.25,(41,18,3));plans[:,-6:]=0
    old=TimedForecast(f).evaluate(plans,s['velocity']);new=AdmissionForecast(f).evaluate(plans,s['velocity'])
    for field in ['minimum','normal_minimum','loss_minimum','terminal_clearance','terminal_speed','positions','velocities']:
        np.testing.assert_allclose(getattr(new,field),getattr(old,field),atol=2e-14,rtol=0)


def test_extended_braking_reserve_matches_explicit_original_rollout():
    s,f=retained();engine=AdmissionForecast(f);plan=np.zeros((18,3));plan[:12]=[.25,0,0];r=engine.evaluate(plan,s['velocity'])
    p=r.positions[:,-1].copy();v=r.velocities[:,-1].copy();expected=np.inf
    parent=TimedForecast(f)
    for step in range(6):
        p,v=parent.advance(p,v,np.zeros_like(v));future=(19+step)*.1
        expected=min(expected,parent.clearance(p,future)[0],parent.clearance(p,future,True)[0])
    assert engine.extension_bounds(r)[0]==pytest.approx(expected,abs=2e-14)


def test_admission_rejects_a_timed_valid_stop_without_a_refuge():
    e=sensed(.9);g=AdmissionShield(e);g.observe(np.zeros(3));plan=np.zeros((18,3))
    r=g.engine.evaluate(plan,np.zeros(3));assert g.engine.valid(r,plan)[0]
    valid,_,_,_=g.admission(r,plan[None]);assert not valid[0]
    assert g.anchor is None


def test_a_previous_measured_refuge_can_witness_a_return():
    e=sensed(.9);g=AdmissionShield(e);g.observe(np.zeros(3));g.anchor=e.estimated_pos.copy();plan=np.zeros((1,18,3));r=g.engine.evaluate(plan,np.zeros(3))
    valid,reserve,error,kind=g.admission(r,plan)
    assert valid[0] and reserve[0]>=.65 and error[0]==0 and kind[0]=='return_to_refuge'


def test_refuge_is_recorded_from_actual_position_and_revoked_on_stale_sensing():
    e=sensed(3.);g=AdmissionShield(e);g.filter([.25,0,0],np.zeros(3))
    assert len(g.refuges)==1 and np.allclose(g.refuges[0],e.estimated_pos) and g.certified
    e.sensor_age=.36;command,_=g.filter([.5,0,0],np.zeros(3))
    assert np.linalg.norm(command)==0 and not g.refuges and g.anchor is None and not g.admission_certified


@pytest.mark.parametrize('bad',[{'bad':'plan'},[[0,0]],np.full((18,3),np.nan),np.tile([.6,0,0],(18,1))])
def test_untrusted_proposals_cannot_bypass_admission_or_work_bound(bad):
    e=sensed(3.);e.proposed_control_plan=bad;g=AdmissionShield(e);g.filter([.25,0,0],np.zeros(3))
    assert g.certified and g.plan_kind!='submitted' and g.programmes_checked<=g.max_programmes


def test_no_full_sensor_points_or_risks_are_dropped_to_save_time():
    _,f=retained();engine=AdmissionForecast(f)
    assert engine.base is f and engine.loss.unknown_speed==f.unknown_speed
    assert len(engine.loss.tracks)==len(f.tracks) and len(engine.loss.hazards)==len(f.hazards)
    assert np.array_equal(engine.loss.points,f.points)
