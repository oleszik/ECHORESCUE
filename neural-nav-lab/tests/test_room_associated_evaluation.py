import copy
import pytest
from echorescue_nav.room_associated_evaluation import assess

def row():
 # Use a real previously accepted trace instead of mirroring modality audit.
 import json
 from pathlib import Path
 r=json.loads(Path('experiments/room_recovery_holdout_1/cpu-0/mission-results.json').read_text())[0]
 r.update(safety_profile='room_traffic_associated_v9',min_dynamic_clearance_m=.6,encounter_steps=50,max_mover_displacement_m=1.,max_actor_path_error_m=.01)
 r['sensor_rays']=1666
 for t in r['control_trace']:t.update(confirmed_motion_tracks=0,uncertain_motion_tracks=0,retained_motion_tracks=0,unclassified_hazard_sets=0,motion_tracks=0,clearance_status='bounded',requested_speed_cap=.5,requested_command=t['safe_command'].copy())
 for t in r['control_trace']:t.update(planner_rechecked_clearance_m=t['predicted_clearance_m'],planner_confirmed_tracks=0,planner_uncertain_tracks=0,planner_hazard_sets=0,planner_wait_certified=False,planner_clearance_certificate=True,planner_hold_clearance_m=2.,planner_motion_hold_clearance_m=2.,actual_motion_hold_clearance_m=2.)
 return r

def test_accepted_mission_still_requires_separate_dynamic_evidence():
 assert assess(row())['passed']

@pytest.mark.parametrize('field,value',[('encounter_steps',0),('max_mover_displacement_m',0.),('min_dynamic_clearance_m',.19),('max_actor_path_error_m',.16),('passed',False),('collision',True),('reset_count',2),('max_coverage_overstatement',.11),('min_body_clearance_m',.19),('aborted',True)])
def test_missing_or_failed_gate_rejects_mission(field,value):
 r=row();r[field]=value;assert not assess(r)['passed']

def test_uncertified_or_nonfinite_moving_command_is_rejected():
 for value in [False,float('nan'),.64]:
  r=row();t=next(t for t in r['control_trace'] if any(abs(x)>1e-9 for x in t['safe_command']))
  if value is False:t['clearance_certificate']=False
  else:t['predicted_clearance_m']=value
  assert not assess(r)['passed']


def test_zero_command_with_violated_clearance_is_rejected_even_if_marked_certified():
 r=row();t=r['control_trace'][0];t['safe_command']=[0.,0.,0.];t['predicted_clearance_m']=-.1
 assert not assess(r)['gates']['command_clearance']

def test_unknown_clearance_is_allowed_only_during_freshness_hold():
 r=row();t=r['control_trace'][0];t.update(safe_command=[0.,0.,0.],predicted_clearance_m=float('nan'),clearance_certificate=False,clearance_status='unknown_freshness_hold',control_sensor_age=.4,mode='hold',freshness_mode='stale')
 assert assess(r)['gates']['command_clearance']
 t['freshness_mode']='normal';t['control_sensor_age']=0.
 assert not assess(r)['gates']['command_clearance']

def test_violated_prediction_cannot_be_disguised_as_unknown_freshness_hold():
 r=row();t=r['control_trace'][0];t.update(safe_command=[0.,0.,0.],predicted_clearance_m=-.1,clearance_certificate=False,clearance_status='unknown_freshness_hold',freshness_mode='reacquire')
 assert not assess(r)['gates']['command_clearance']


def test_requested_flow_speed_limit_is_independently_rechecked():
 r=row();t=r['control_trace'][0];t['requested_speed_cap']=.12;t['requested_command']=[.2,0.,0.]
 assert not assess(r)['gates']['requested_speed_limit']


def test_alternate_inspection_cannot_fabricate_coverage_or_entry():
 r=row();r['vantage_events']=[dict(kind='covered_room_safe_inspection',room=2,position=[6.,5.,2.],coverage=.9,step=r['samples'][0]['step'])]
 assert not assess(r)['gates']['vantage_evidence']


def test_inconsistent_uncertainty_counts_reject_qualification():
 r=row();r['control_trace'][0]['uncertain_motion_tracks']=1
 assert not assess(r)['gates']['uncertainty_accounting']

def test_reported_scan_density_must_match_the_actual_backend_contract():
 r=row();r['sensor_rays']=834;assert not assess(r)['gates']['sensor_density']


def test_mismatched_independent_forecast_rejects_mission():
 r=row();r['control_trace'][0]['planner_rechecked_clearance_m']+=.1
 assert not assess(r)['passed']

def test_planner_cannot_ignore_uncertain_risks_in_its_accounting():
 r=row();r['control_trace'][0]['planner_uncertain_tracks']=1
 assert not assess(r)['passed']

def test_planned_wait_requires_both_independent_certificates():
 r=row();t=r['control_trace'][0];t['planner_wait_certified']=True;t['planner_motion_hold_clearance_m']=.99
 assert not assess(r)['passed']

def test_static_nearwall_wait_can_pass_when_both_motion_forecasts_are_clear():
 r=row();t=r['control_trace'][0];t.update(planner_wait_certified=True,planner_clearance_certificate=True,clearance_certificate=True,planner_hold_clearance_m=.8,predicted_hold_clearance_m=.8,planner_motion_hold_clearance_m=2.,actual_motion_hold_clearance_m=2.)
 assert assess(r)['passed']
