from copy import deepcopy
import numpy as np
from echorescue_nav.room_source_onset import signed_source_evidence,local_patch,optimistic_earlier_recovery

BOXES=np.array([[[7.,0.,0.],[7.2,10.,4.]]])


def test_owned_source_reports_single_threshold_violation_without_retirement():
    proof=dict(source_origin=[4.,5.,2.],source_rays=[[1.,0.,0.]]*3,source_ranges=[3.,2.939,3.04],supported=False)
    original=deepcopy(proof);r=signed_source_evidence(proof,BOXES)
    assert r['points']==3 and r['below_foreground_limit']==1 and r['above_background_limit']==0
    assert not r['supported_by_frozen_rule'] and proof==original
    assert not signed_source_evidence(dict(source_rays=[],source_ranges=[]),BOXES)['available']


def test_hindsight_roi_ignores_dropout_and_cannot_claim_object_exclusion():
    frame=dict(stamp=.3,position=[4.,5.,2.],offset=[0.,0.,0.],rays=[[1.,0.,0.]]*2,ranges=[3.,10.])
    r=local_patch(frame,np.array([7.,5.,2.]),np.array([.2,.2,.2]),np.zeros(3),BOXES)
    assert r['points']==1 and r['below_foreground_limit']==0
    assert 'not runtime track ownership' in r['scope']


def record():return dict(control_number=1,cap=.2,velocity=[0.,0.,0.],snapshot=dict(position=[4.,5.,2.],now=0.,acceleration=3.,unknown_speed=.8,tracks=[]),refuge_history=[dict(position=[4.,5.,2.])])


def test_hypothetical_fresh_risk_can_rule_out_recovery_without_mutating_inputs():
    r=record();source=dict(centre=[4.8,5.,2.],half=[.5,.5,.4]);original=deepcopy((r,source))
    out=optimistic_earlier_recovery(r,source)
    assert out['all_branches_ruled_out'] and out['optimistic_candidate_count']==0
    assert out['counterfactual_risk_count']==out['existing_risk_count']+1
    assert (r,source)==original


def test_favourable_counterfactual_candidates_are_not_certified_flight_claims():
    out=optimistic_earlier_recovery(record(),dict(centre=[9.,5.,2.],half=[.5,.5,.4]))
    assert out['optimistic_candidate_count']>0
    assert 'not full guard certificates' in out['scope'] and 'not an online-available prediction' in out['scope']
