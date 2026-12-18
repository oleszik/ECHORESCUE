"""Summarize retained development results; never emits qualification claims."""
import argparse,hashlib,json
from collections import Counter
from pathlib import Path
import numpy as np
from echorescue_nav.room_timed_evaluation import assess


def summarize(folder):
    p=Path(folder)/'mission-results.json'
    if not p.exists():
        interruption=Path(folder)/'interruption.json'
        return dict(folder=str(folder),complete=False,interruption=json.loads(interruption.read_text()) if interruption.exists() else None)
    results=[]
    for r in json.loads(p.read_text()):
        if r['safety_profile']=='room_traffic_turning_v11':
            from echorescue_nav.room_turning_evaluation import assess as evaluate
        else:evaluate=assess
        a=evaluate(r);tr=r['control_trace']
        finite=[t for t in tr if np.isfinite(t['predicted_clearance_m'])]
        results.append(dict(seed=r['seed'],backend=r['backend'],beacon_present=r['beacon_present'],qualified=False,development_gates_passed=a['passed'],failed_gates=[k for k,v in a['gates'].items() if not v],steps=r['steps'],rooms_completed=len(r['room_results']),collision=r['collision'],returned=r['returned'],home_error_m=r['home_error_m'],minimum_body_clearance_m=r['min_body_clearance_m'],encounter_steps=r['encounter_steps'],uncertified_controls=sum(not t['clearance_certificate'] and t['clearance_status']!='unknown_freshness_hold' for t in tr),plan_kinds=dict(Counter(t['plan_kind'] for t in tr)),constant_command_reference_violations=int(sum(np.isfinite(t['constant_command_reference_bound_m']) and t['constant_command_reference_bound_m']<.65 for t in tr)),maximum_independent_recheck_error_m=max((abs(t['predicted_clearance_m']-t['planner_rechecked_clearance_m']) for t in finite),default=0.),maximum_terminal_speed_m_s=max((t['terminal_speed_m_s'] for t in finite),default=0.),minimum_timed_bound_m=min((t['predicted_clearance_m'] for t in finite),default=None)))
    latest=json.loads((Path(folder)/'latest.json').read_text());elapsed=latest['updated_at']-(Path(folder)/'mission-identity.json').stat().st_mtime
    return dict(folder=str(folder),complete=True,wall_seconds=elapsed,mission_results_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),cases=results)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('folders',type=Path,nargs='+');ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    result=dict(status='development_only_not_qualified',runs=[summarize(p) for p in a.folders]);a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
