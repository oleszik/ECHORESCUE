"""Synthetic audit fixtures isolate admission and compute gates."""
import numpy as np
import pytest
from test_room_timed_evaluation import row as timed_row
from echorescue_nav.room_admission_evaluation import assess


def row():
    r=timed_row();r['safety_profile']='room_traffic_admission_v12'
    r['control_trace'][0].update(measured_control_position=[5.,5.,2.],admission_certified=True,admission_kind='new_refuge',admission_anchor=None,admission_anchor_error_m=float('inf'),admission_terminal_bound_m=1.,admission_rechecked_bound_m=1.,programmes_checked=76,planner_programmes_checked=74,planner_compute_seconds=.02,guard_compute_seconds=.02)
    return r


def test_qualified_refuge_has_matching_independent_reserve_and_bounded_work():
    g=assess(row())['gates']
    for key in ['refuge_admission','independent_admission_bounds','bounded_candidate_work','observed_compute_deadline']:assert g[key]


@pytest.mark.parametrize('field,value,gate',[
    ('admission_certified',False,'refuge_admission'),
    ('admission_terminal_bound_m',.99,'refuge_admission'),
    ('admission_rechecked_bound_m',1.01,'independent_admission_bounds'),
    ('programmes_checked',89,'bounded_candidate_work'),
    ('planner_programmes_checked',89,'bounded_candidate_work'),
    ('guard_compute_seconds',.081,'observed_compute_deadline'),
    ('planner_compute_seconds',float('nan'),'observed_compute_deadline'),
    ('guard_compute_seconds',-.01,'observed_compute_deadline'),
])
def test_failed_admission_or_work_gate_cannot_be_promoted(field,value,gate):
    r=row();r['control_trace'][0][field]=value
    assert not assess(r)['gates'][gate]


def test_return_refuge_must_be_a_previously_measured_position():
    r=row();t=r['control_trace'][0];t.update(admission_kind='return_to_refuge',admission_anchor=[5.,5.,2.],admission_anchor_error_m=.1,admission_terminal_bound_m=.7,admission_rechecked_bound_m=.7)
    assert assess(r)['gates']['refuge_admission']
    t['admission_anchor']=[5.5,5.,2.]
    assert not assess(r)['gates']['refuge_admission']
