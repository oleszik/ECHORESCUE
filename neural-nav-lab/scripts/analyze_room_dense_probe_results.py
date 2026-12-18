"""Summarize measured runs and terminal owned-source residuals offline."""
import argparse,json
from pathlib import Path
import numpy as np
from echorescue_nav.room_static_prior import load_manifest,expected_hits


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);a=p.parse_args()
    rows=[]
    for name in ['comparison','blocker']:
        r=json.loads((a.results/name/'mission-results.json').read_text())[0];ts=r['control_trace'];last=ts[-1]
        rows.append(dict(run=name,seed=r['seed'],steps=r['steps'],passed=r['passed'],collision=r['collision'],min_body_clearance_m=r['min_body_clearance_m'],rooms_entered=r['reference_coverage']['rooms_entered'],coverage=r['reference_coverage']['coverage_by_room'],max_instrumented_compute_ms=max(sum(t[k] for k in ['planner_compute_seconds','guard_compute_seconds','sensor_acquisition_seconds']) for t in ts)*1000,max_rays=max(t['sensor_acquired_rays'] for t in ts),final={k:last[k] for k in ['admission_anchor','admission_terminal_bound_m','normal_plan_clearance_m','loss_plan_clearance_m','terminal_speed_m_s','provisional_uncertain_tracks','programmes_checked']}))
    diagnostic=json.loads((a.results/'diagnostic-comparison/mission-results.json').read_text())[0]
    ordinary=json.loads((a.results/'comparison/mission-results.json').read_text())[0]
    same=[t['safe_command'] for t in ordinary['control_trace']]==[t['safe_command'] for t in diagnostic['control_trace']]
    if not same:raise ValueError('Diagnostic commands differ from measured run')
    (a.results/'comparison-summary.json').write_text(json.dumps(dict(runs=rows,diagnostic_commands_identical=same),indent=2)+'\n')
    prior=load_manifest(a.maps,a.maps_sha256,diagnostic['seed'])
    hypotheses=diagnostic['visibility_records'][-1]['hypotheses']
    sources=[]
    for q in hypotheses:
        proof=q.get('source_proof')
        if proof is None or not proof['source_ranges']:continue
        rays=np.array(proof['source_rays']);measured=np.array(proof['source_ranges'])
        expected,_=expected_hits(np.array(proof['source_origin']),rays,prior.boxes);residual=measured-expected
        sources.append(dict(centre=q['centre'],source_stamp=proof['source_stamp'],points=len(measured),below_foreground_limit=int((residual<-.06).sum()),above_background_limit=int((residual>.10).sum()),minimum_residual_m=float(residual.min()),maximum_residual_m=float(residual.max()),supported=proof['supported']))
    (a.results/'source-residual.json').write_text(json.dumps(dict(sources=sources,scope='Source signed-range diagnostic only; no risk retirement'),indent=2)+'\n')
    print(json.dumps(dict(runs=len(rows),diagnostic_commands_identical=same,terminal_sources=len(sources))))

if __name__=='__main__':main()
