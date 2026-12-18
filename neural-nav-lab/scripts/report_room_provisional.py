"""Retained development audit, including explicit early terminations."""
import argparse,json,hashlib
from pathlib import Path
from collections import Counter
import numpy as np
from importlib import import_module
PROFILES={'room_traffic_provisional_wall_v14d':'room_provisional_wall_evaluation','room_traffic_provisional_temporal_v14e':'room_provisional_temporal_evaluation','room_traffic_provisional_robust_v14h':'room_provisional_robust_evaluation'}
def assess(row):return import_module('echorescue_nav.'+PROFILES[row['safety_profile']]).assess(row)

def summarize(folder):
    folder=Path(folder);file=folder/'mission-results.json'
    if not file.exists():return dict(folder=str(folder),runner_finished=False)
    cases=[]
    for r in json.loads(file.read_text()):
        checked=assess(r);tr=r['control_trace'];compute=np.array([t['planner_compute_seconds']+t['guard_compute_seconds'] for t in tr]);cert=[t for t in tr if t['clearance_status']!='unknown_freshness_hold']
        fields=['safety_profile','seed','backend','beacon_present','collision','returned','steps','home_error_m','min_body_clearance_m','min_dynamic_clearance_m','encounter_steps','phase','settled','search_completed']
        case={k:r[k] for k in fields};case.update(rooms_completed=len(r['room_results']),all_development_gates_passed=checked['passed'],qualified=False,failed_gates=[k for k,v in checked['gates'].items() if not v],early_stop_reason=r.get('early_stop_reason'),uncertified_controls=sum(not t['clearance_certificate'] for t in cert),admission_kinds=dict(Counter(t['admission_kind'] for t in tr)),maximum_programmes_checked=max(t['programmes_checked'] for t in tr),maximum_planner_programmes=max(t['planner_programmes_checked'] for t in tr),compute_median_seconds=float(np.median(compute)),compute_p95_seconds=float(np.quantile(compute,.95)),compute_maximum_seconds=float(max(compute)),compute_deadline_misses=int(sum(compute>.1)),guard_filter_maximum_seconds=max(t['guard_compute_seconds'] for t in tr),planner_maximum_seconds=max(t['planner_compute_seconds'] for t in tr),maximum_independent_admission_error_m=max((abs(t['admission_terminal_bound_m']-t['admission_rechecked_bound_m']) for t in cert),default=0.),minimum_timed_bound_m=min((t['predicted_clearance_m'] for t in cert),default=None))
        bad=next((t for t in cert if not t['clearance_certificate']),None)
        case['provisional_control_steps']=sum(t.get('provisional_uncertain_tracks',0)>0 for t in tr)
        case['maximum_provisional_tracks']=max(t.get('provisional_uncertain_tracks',0) for t in tr)
        case['first_uncertified']=None if bad is None else {k:bad[k] for k in ['step','admission_kind','admission_terminal_bound_m','predicted_clearance_m','measured_control_position','admission_anchor','plan_kind','provisional_hypotheses']}
        cases.append(case)
    return dict(folder=str(folder),runner_finished=True,mission_results_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),cases=cases)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('folders',type=Path,nargs='+');ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    result=dict(status='development_only_not_qualified',runs=[summarize(p) for p in a.folders]);a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
