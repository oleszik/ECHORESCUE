"""Audit tests use synthetic certificate fields, not qualification evidence."""
import copy
import numpy as np
import pytest
from test_room_associated_evaluation import row as parent_row
from echorescue_nav.room_timed_evaluation import assess


def row():
    r=parent_row();r['safety_profile']='room_traffic_timed_v10'
    # One synthetic stopped control is enough to isolate the new audit gate.
    t=copy.deepcopy(r['control_trace'][0]);r['control_trace']=[t]
    t.update(safe_command=[0.,0.,0.],selected_control_plan=np.zeros((18,3)).tolist(),predicted_clearance_m=1.,planner_rechecked_clearance_m=1.,normal_plan_clearance_m=1.,loss_plan_clearance_m=1.,terminal_clearance_m=1.,terminal_speed_m_s=0.,planner_terminal_clearance_m=1.,planner_terminal_speed_m_s=0.)
    return r


def test_stopped_programme_satisfies_timed_contract():
    assert assess(row())['gates']['timed_backup_contract']


@pytest.mark.parametrize('field,value',[
    ('terminal_speed_m_s',.151),('terminal_clearance_m',.649),
    ('loss_plan_clearance_m',.649),('normal_plan_clearance_m',float('nan')),
    ('planner_terminal_clearance_m',1.01),('planner_terminal_speed_m_s',.01),
    ('selected_control_plan',[]),('selected_control_plan',{'bad':'plan'}),
])
def test_invalid_backup_rejects_contract(field,value):
    r=row();r['control_trace'][0][field]=value
    assert not assess(r)['gates']['timed_backup_contract']


@pytest.mark.parametrize('index', [0,17])
def test_executed_first_setpoint_and_terminal_stop_are_checked(index):
    r=row();r['control_trace'][0]['selected_control_plan'][index][0]=.1
    assert not assess(r)['gates']['timed_backup_contract']


def test_freshness_hold_requires_zero_programme():
    r=row();t=r['control_trace'][0]
    t.update(clearance_status='unknown_freshness_hold',predicted_clearance_m=float('nan'),planner_rechecked_clearance_m=float('nan'))
    assert assess(r)['gates']['timed_backup_contract']
    t['selected_control_plan'][3][0]=.1
    assert not assess(r)['gates']['timed_backup_contract']
