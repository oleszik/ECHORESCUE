"""Audit actual v32 runs separately from fixed-state v30 counterfactuals."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    rows=[];counterfactuals=[]
    for name in ['comparison','blocker']:
        path=a.results/name/'mission-results.json';r=json.loads(path.read_text())[0];trace=r['control_trace']
        proposed=[t for t in trace if t['return_synthesis']['status']=='proposed']
        matched=[t for t in proposed if t['admission_certified'] and np.allclose(t['safe_command'],t['return_synthesis']['first_command'],atol=1e-8,rtol=0)]
        last=trace[-1]
        rows.append(dict(run=name,input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),seed=r['seed'],passed=r['passed'],steps=r['steps'],collision=r['collision'],min_body_clearance_m=r['min_body_clearance_m'],rooms_entered=r['reference_coverage']['rooms_entered'],coverage=r['reference_coverage']['coverage_by_room'],proposed_return_ticks=len(proposed),certified_executed_first_commands=len(matched),max_instrumented_compute_ms=max(sum(t[k] for k in ['planner_compute_seconds','guard_compute_seconds','sensor_acquisition_seconds']) for t in trace)*1000,final={k:last[k] for k in ['admission_anchor','admission_terminal_bound_m','admission_anchor_error_m','normal_plan_clearance_m','loss_plan_clearance_m','terminal_speed_m_s','provisional_uncertain_tracks','programmes_checked','reserve_retreat_mode']},final_return_proposal=last['return_synthesis']))
        diagnostic_path=a.results/('v30-counterfactual-'+name)/'mission-results.json'
        d=json.loads(diagnostic_path.read_text())[0]
        old_path=Path('results/room-lateral')/name/'mission-results.json';old=json.loads(old_path.read_text())[0]
        same=[t['safe_command'] for t in d['control_trace']]==[t['safe_command'] for t in old['control_trace']]
        if not same:raise ValueError('Counterfactual capture changed original v30 commands')
        for capture in d['return_counterfactuals']:
            checks=capture['checks'];counterfactuals.append(dict(run=name,input_sha256=hashlib.sha256(diagnostic_path.read_bytes()).hexdigest(),original_sha256=hashlib.sha256(old_path.read_bytes()).hexdigest(),original_commands_identical=same,original_steps=old['steps'],programmes=len(checks),admitted_programmes=sum(x['admitted'] for x in checks),maximum_reserve_m=max(x['reserve_m'] for x in checks),maximum_admitted_reserve_m=max((x['reserve_m'] for x in checks if x['admitted']),default=None),minimum_anchor_error_m=min(x['anchor_error_m'] for x in checks),admitted_indices=[x['index'] for x in checks if x['admitted']],scope='Independent admission and retreat mask checked against exact original guard forecast. Planner observed-space map not checked; no command substituted. Instrumented timing invalid.'))
    result=dict(runs=rows,counterfactuals=counterfactuals,scope='Known development cases only; local return repair does not imply completed navigation.')
    def finite(value):
        if isinstance(value,dict):return {k:finite(v) for k,v in value.items()}
        if isinstance(value,list):return [finite(v) for v in value]
        if isinstance(value,float) and not np.isfinite(value):return None
        return value
    result=finite(result)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps(result,allow_nan=False))

if __name__=='__main__':main()
