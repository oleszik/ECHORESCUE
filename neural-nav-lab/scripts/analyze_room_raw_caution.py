"""Summarize warning-component controls separately from actual v33 missions."""
import argparse,json,hashlib
from pathlib import Path
from collections import Counter
import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    runs=[]
    for name in ['comparison','blocker']:
        path=a.results/name/'mission-results.json';r=json.loads(path.read_text())[0];trace=r['control_trace']
        proposed=[t for t in trace if t['raw_caution']['status']=='proposed']
        matched=[t for t in proposed if t['admission_certified'] and np.allclose(t['safe_command'],t['raw_caution']['first_command'],atol=1e-8,rtol=0)]
        last=trace[-1]
        runs.append(dict(run=name,input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),seed=r['seed'],steps=r['steps'],passed=r['passed'],collision=r['collision'],min_body_clearance_m=r['min_body_clearance_m'],rooms_entered=r['reference_coverage']['rooms_entered'],coverage=r['reference_coverage']['coverage_by_room'],cue_ticks=sum(bool(t['raw_caution']['cue']['count']) for t in trace),first_cue_tick=next((t['step'] for t in trace if t['raw_caution']['cue']['count']),None),caution_states=dict(Counter(t['raw_caution']['status'] for t in trace)),certified_executed_caution_first_commands=len(matched),first_executed_caution_tick=None if not matched else matched[0]['step'],max_instrumented_compute_ms=max(sum(t[k] for k in ['planner_compute_seconds','guard_compute_seconds','sensor_acquisition_seconds']) for t in trace)*1000,final={k:last[k] for k in ['admission_anchor','admission_terminal_bound_m','admission_anchor_error_m','normal_plan_clearance_m','loss_plan_clearance_m','terminal_speed_m_s','provisional_uncertain_tracks','programmes_checked']}))
    benchmark_path=a.results/'benchmark.json';benchmark=json.loads(benchmark_path.read_text())
    for name,h in benchmark['source_sha256'].items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=h:raise ValueError('Benchmark source changed: '+name)
    selected=[g for g in benchmark['groups'] if g['profile']=='responsive15' and g['view']=='stationary' and ((g['noise_sigma_m']==.025 and g['pose_component_bound_m']==.03) or (g['noise_sigma_m']==0 and g['pose_component_bound_m']==0))]
    result=dict(runs=runs,component_benchmark=dict(sequences=benchmark['sequences'],frames=benchmark['sequences']*benchmark['frames_per_sequence'],elapsed_seconds=benchmark['elapsed_seconds'],input_sha256=hashlib.sha256(benchmark_path.read_bytes()).hexdigest(),selected_groups=selected,scope=benchmark['scope']),scope='Early caution is untrusted planner advice. Warning counts are not true actor detections, and longer failed missions are not navigation qualification.')
    def finite(x):
        if isinstance(x,dict):return {k:finite(v) for k,v in x.items()}
        if isinstance(x,list):return [finite(v) for v in x]
        return None if isinstance(x,float) and not np.isfinite(x) else x
    result=finite(result);a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps(result,allow_nan=False))

if __name__=='__main__':main()
