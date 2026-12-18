"""Independent acceptance accounting; never imported by the controller."""
import numpy as np
from .mission_audit import audit

def assess(row):
    completed=row['room_results'];reference=row['reference_coverage'];trace=row['control_trace']
    rooms=len(completed)==3 and [r['room'] for r in completed]==[0,1,2]
    coverage=rooms and all(r['coverage']>=.85 and r['completed_step']<=row['return_started_step'] for r in completed) and reference['rooms_entered']==[0,1,2] and min(reference['coverage_by_room'])>=.8
    def command_ok(t):
        command=np.asarray(t['safe_command'])
        if not np.all(np.isfinite(command)) or np.linalg.norm(command)>.500001:return False
        bound=t['predicted_clearance_m']
        if t['clearance_certificate']:
            # Zero commands need the same modeled separation as moving ones.
            return bool(np.isfinite(bound) and bound>=.65-1e-8 and t.get('clearance_status')=='bounded')
        return bool(t.get('clearance_status')=='unknown_freshness_hold' and not np.isfinite(bound) and np.linalg.norm(command)<1e-9 and (not t['control_frame_valid'] or t['control_sensor_age']>.35 or t.get('freshness_mode') in ['stale','reacquire']))
    commands=bool(trace) and all(command_ok(t) for t in trace)
    gates=dict(requested_speed_limit=all(np.isfinite(t['requested_speed_cap']) and 0<=t['requested_speed_cap']<=.5 and np.linalg.norm(t['requested_command'])<=t['requested_speed_cap']+1e-8 for t in trace),reported_passed=bool(row['passed']),correct_profile=row['safety_profile']=='room_traffic_refuge_v4',command_audit=bool(audit(trace)['passed']),command_clearance=commands,coverage=bool(coverage),one_reset=row['reset_count']==1,no_collision=not row['collision'],body_clearance=row['min_body_clearance_m']>=.20,moving_body_clearance=row['min_dynamic_clearance_m']>=.20,coverage_accuracy=row['max_coverage_overstatement']<=.10,real_encounter=row['encounter_steps']>=10,occupants_moved=row['max_mover_displacement_m']>=.5,physical_path=row['max_actor_path_error_m']<=.15,search=row['search_completed'] and row['correct_search_result'],returned=row['returned'] and row['settled'] and row['home_error_m']<=.65,mission_complete=row['phase']=='complete' and not row['aborted'])
    return dict(passed=bool(all(gates.values())),gates=gates)
