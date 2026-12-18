import copy
import pytest
from echorescue_nav.room_traffic_evaluation import assess

def row():
 # Use a real previously accepted trace instead of mirroring modality audit.
 import json
 from pathlib import Path
 r=json.loads(Path('experiments/room_recovery_holdout_1/cpu-0/mission-results.json').read_text())[0]
 r.update(safety_profile='room_traffic_measured_v1',min_dynamic_clearance_m=.6,encounter_steps=50,max_mover_displacement_m=1.,max_actor_path_error_m=.01)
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
