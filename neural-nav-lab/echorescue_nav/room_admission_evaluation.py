"""Physical/timed gates plus independent admission and measured compute limits."""
import numpy as np
from .room_timed_evaluation import assess as previous_assess

def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_timed_v10';result=previous_assess(adapted);gates=result['gates'];trace=row['control_trace']
    gates['correct_profile']=row['safety_profile']=='room_traffic_admission_v12'
    history=[];checks=[];rechecks=[]
    for t in trace:
        history.append(t.get('measured_control_position',[np.nan]*3))
        if t['clearance_status']=='unknown_freshness_hold':
            checks.append(not t.get('admission_certified',True) and np.linalg.norm(t['safe_command'])<1e-9);rechecks.append(np.isnan(t.get('admission_terminal_bound_m',np.nan)));continue
        bound=t.get('admission_terminal_bound_m',np.nan);anchor=t.get('admission_anchor');kind=t.get('admission_kind')
        admitted=t.get('admission_certified') is True and np.isfinite(bound)
        if kind=='new_refuge':admitted &= bound>=1.-1e-8
        elif kind=='return_to_refuge':
            admitted &= bound>=.65-1e-8 and anchor is not None
            if anchor is not None:
                anchor=np.asarray(anchor);plan=np.asarray(t['selected_control_plan'])
                # Anchor evidence must precede execution, within measured range.
                admitted &= anchor.shape==(3,) and np.isfinite(anchor).all() and np.min(np.linalg.norm(np.asarray(history)-anchor,axis=1))<=1e-8 and np.linalg.norm(np.asarray(history[-1])-anchor)<=1.+1e-8 and 0<=t.get('admission_anchor_error_m',np.inf)<=.30+1e-8
        else:admitted=False
        checks.append(bool(admitted));a=t.get('admission_rechecked_bound_m',np.nan);rechecks.append(bool(np.isfinite(a) and np.isfinite(bound) and abs(a-bound)<=1e-8))
    gates['refuge_admission']=all(checks)
    gates['independent_admission_bounds']=all(rechecks)
    gates['bounded_candidate_work']=all(type(t.get('programmes_checked')) is int and 0<=t['programmes_checked']<=88 and type(t.get('planner_programmes_checked')) is int and 0<=t['planner_programmes_checked']<=88 for t in trace)
    gates['observed_compute_deadline']=all(np.isfinite(t.get('planner_compute_seconds',np.nan)) and np.isfinite(t.get('guard_compute_seconds',np.nan)) and t['planner_compute_seconds']>=0 and t['guard_compute_seconds']>=0 and t['planner_compute_seconds']+t['guard_compute_seconds']<=.1 for t in trace)
    result['passed']=bool(all(gates.values()));return result
