"""Summarize warning suppression, body-warning losses and replay timing."""
import argparse,json,hashlib
from pathlib import Path


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    bp=a.results/'benchmark.json';rp=a.results/'replay.json';b=json.loads(bp.read_text());replay=json.loads(rp.read_text())
    for name,h in b['source_sha256'].items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=h:raise ValueError('Benchmark source differs: '+name)
    selected=[g for g in b['groups'] if g['profile']=='responsive15' and g['view']=='stationary' and g['scene'] in ['static_edge','thin_crossing'] and ((g['noise_sigma_m']==.025 and g['pose_component_bound_m']==.03) or (g['noise_sigma_m']==0 and g['pose_component_bound_m']==0))]
    def group(score,scene,sigma=.025,pose=.03):return next(g for g in selected if g['score']==score and g['scene']==scene and g['noise_sigma_m']==sigma and g['pose_component_bound_m']==pose)
    screening=[]
    for score in ['two_frames','three_frames','decay_1p5']:
        static=group(score,'static_edge');actor=group(score,'thin_crossing');clean=group(score,'thin_crossing',0.,0.)
        screening.append(dict(score=score,static_warning_sequences=static['warning_sequences'],raw_static_warning_sequences=group('raw','static_edge')['warning_sequences'],body_warning_sequences=actor['body_contributed_sequences'],raw_body_warning_sequences=group('raw','thin_crossing')['body_contributed_sequences'],clean_body_warning_sequences=clean['body_contributed_sequences'],reduces_static_without_losing_representative_body_coverage=static['warning_sequences']<group('raw','static_edge')['warning_sequences'] and actor['body_contributed_sequences']>=group('raw','thin_crossing')['body_contributed_sequences'] and clean['body_contributed_sequences']>=group('raw','thin_crossing',0.,0.)['body_contributed_sequences']))
    out=dict(benchmark_input_sha256=hashlib.sha256(bp.read_bytes()).hexdigest(),replay_input_sha256=hashlib.sha256(rp.read_bytes()).hexdigest(),sequences=b['sequences'],score_sequences=b['score_sequences'],raw_comparator_exact=b['raw_comparator_exact'],selected_groups=selected,screening=screening,replay=[{k:r[k] for k in ['run','latest_sampled_optimistic_candidate_control','summaries']} for r in replay['analyses']],mission_rollouts_performed=False,scope='Exploratory component/replay screen, not proof of detector reliability or mission safety. All scores lose body-warning coverage in the representative noisy control. No runtime score replacement or training justified.')
    a.output.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n');print(json.dumps(out['screening']))

if __name__=='__main__':main()
