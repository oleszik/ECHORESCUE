"""Independent acceptance accounting; never imported by the controller."""
import numpy as np
from .mission_audit import audit

def assess(row):
    completed=row['room_results'];reference=row['reference_coverage'];trace=row['control_trace']
    rooms=len(completed)==3 and [r['room'] for r in completed]==[0,1,2]
    coverage=rooms and all(r['coverage']>=.85 and r['completed_step']<=row['return_started_step'] for r in completed) and reference['rooms_entered']==[0,1,2] and min(reference['coverage_by_room'])>=.8
    commands=bool(trace) and all(t['clearance_certificate'] and np.all(np.isfinite(t['safe_command'])) and np.linalg.norm(t['safe_command'])<=.500001 and (np.linalg.norm(t['safe_command'])<1e-9 or (np.isfinite(t['predicted_clearance_m']) and t['predicted_clearance_m']>=.65-1e-8)) for t in trace)
    gates=dict(reported_passed=bool(row['passed']),correct_profile=row['safety_profile']=='room_traffic_measured_v1',command_audit=bool(audit(trace)['passed']),command_clearance=commands,coverage=bool(coverage),one_reset=row['reset_count']==1,no_collision=not row['collision'],body_clearance=row['min_body_clearance_m']>=.20,moving_body_clearance=row['min_dynamic_clearance_m']>=.20,coverage_accuracy=row['max_coverage_overstatement']<=.10,real_encounter=row['encounter_steps']>=10,occupants_moved=row['max_mover_displacement_m']>=.5,physical_path=row['max_actor_path_error_m']<=.15,search=row['search_completed'] and row['correct_search_result'],returned=row['returned'] and row['settled'] and row['home_error_m']<=.65,mission_complete=row['phase']=='complete' and not row['aborted'])
    return dict(passed=bool(all(gates.values())),gates=gates)
