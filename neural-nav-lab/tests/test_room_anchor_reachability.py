from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.room_anchor_reachability import reachable_extension,risk_upper_bound,assess
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_admission_safety import AdmissionShield


def engine(risks=(),position=(4.,5.,2.)):
    return AdmissionForecast(MotionForecast(position,0.,np.empty((0,3)),risks,[]))


def test_outer_boxes_contain_random_norm_bounded_clipped_trajectories():
    rng=np.random.default_rng(413);e=engine();v=np.array([-.7,.45,-.3]);cap=.5
    boxes=reachable_extension(e,v,cap)
    plans=rng.uniform(-1,1,(2000,18,3));plans*=rng.random((2000,18,1))*cap/np.maximum(np.linalg.norm(plans,axis=2,keepdims=True),1e-9);plans[:,12:]=0
    result=e.evaluate(plans,v);p=result.positions[:,-1];vv=result.velocities[:,-1]
    for lo,hi in boxes:
        p,vv=e.advance(p,vv,np.zeros_like(vv))
        assert np.all(p>=lo-1e-10) and np.all(p<=hi+1e-10)


def test_single_risk_upper_bound_dominates_measured_programme_reserves():
    q=Risk(np.array([6.7,5.1,2.]),np.array([.5,.4,.4]),np.array([.1,-.05,0.]),0.,True,True)
    e=engine([q]);rng=np.random.default_rng(510);v=np.array([.1,-.2,0.]);cap=.5
    plans=rng.normal(size=(500,18,3));plans*=cap/np.maximum(np.linalg.norm(plans,axis=2,keepdims=True),1e-9);plans[:,12:]=0
    result=e.evaluate(plans,v);upper=risk_upper_bound(e,reachable_extension(e,v,cap))['upper_bound_m']
    assert np.all(e.extension_bounds(result)<=upper+1e-7)


def test_return_endpoint_constraint_and_empty_region_are_conservative():
    e=engine();v=np.zeros(3);cap=.5
    assert reachable_extension(e,v,cap,np.array([9.,9.,2.])) is None
    a=assess(e,v,cap,np.array([9.,9.,2.]))
    assert a['return_refuge_ruled_out'] and not a['new_refuge_ruled_out']


def test_nearby_unknown_can_rule_out_every_branch_without_dropping_risk():
    q=Risk(np.array([4.8,5.,2.]),np.array([.5,.5,.4]),np.zeros(3),0.,True,True)
    e=engine([q]);a=assess(e,np.zeros(3),.2,None)
    assert a['all_admission_branches_ruled_out']
    assert len(e.base.tracks)==1 and e.base.unknown_speed==.8
    plans=np.zeros((1,18,3));result=e.evaluate(plans,np.zeros(3))
    assert not AdmissionShield.admission(SimpleNamespace(engine=e,cap=.2,anchor=None),result,plans)[0].any()


def test_loose_positive_bound_does_not_claim_feasibility_and_invalid_cap_refused():
    e=engine();a=assess(e,np.zeros(3),.5,None)
    assert not a['all_admission_branches_ruled_out']
    assert 'Positive bounds do not establish feasibility' in a['scope']
    with pytest.raises(ValueError):reachable_extension(e,np.zeros(3),float('nan'))
