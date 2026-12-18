"""Audit source onset, delivery timing and favourable early-detection scenarios."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_source_onset import signed_source_evidence,local_patch,optimistic_earlier_recovery


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    analyses=[]
    for name in ['comparison','blocker']:
        path=a.results/name/'mission-results.json';row=json.loads(path.read_text())[0]
        old_path=Path('results/room-return-region')/name/'mission-results.json';old=json.loads(old_path.read_text())[0]
        if [t['safe_command'] for t in row['control_trace']] != [t['safe_command'] for t in old['control_trace']]:raise ValueError('Raw capture changed original policy commands')
        records=row['anchor_reachability_records'];last=records[-1]
        witness=last['assessment']['new_refuge']['witness'];centre=np.array(witness['centre'])
        source=min(last['source_hypotheses'],key=lambda q:np.linalg.norm(np.array(q['centre'])-centre))
        if np.linalg.norm(np.array(source['centre'])-centre)>1e-8 or source['source_proof'] is None:raise ValueError('Bounding source ownership unavailable')
        proof=source['source_proof'];prior=load_manifest(a.maps,a.maps_sha256,row['seed'])
        exact=signed_source_evidence(proof,prior.boxes)
        stamp=source['stamp'];acquired=next(r for r in records if r['freshest_acquired_stamp']>=stamp-1e-8)
        delivered=next(r for r in records if abs(r['delivered_stamp']-stamp)<1e-8)
        first_owned=next(r for r in records if any(abs(q['stamp']-stamp)<1e-8 and np.linalg.norm(np.array(q['centre'])-centre)<1e-8 for q in r['source_hypotheses']))
        patches=[]
        loss_bias=np.array(last['map_validation']['bias']);target=centre-loss_bias
        for f in sorted(row['source_onset_frames'].values(),key=lambda f:f['stamp']):
            if not stamp-2.-1e-8<=f['stamp']<=stamp+1e-8:continue
            original_delivery=next((r for r in records if abs(r['delivered_stamp']-f['stamp'])<1e-8),None)
            if original_delivery is None:continue
            bias=np.array(original_delivery['map_validation']['bias'])
            patch=local_patch(f,target,np.array(source['measured_half']),bias,prior.boxes)
            patch['first_delivered_control']=original_delivery['control_number']
            patches.append(patch)
        opportunities=[optimistic_earlier_recovery(r,source) for r in records[-21:] if 'snapshot' in r]
        raw_time=acquired['snapshot']['now'];earlier=[r for r in opportunities if r['optimistic_candidate_count']>0]
        latest=None if not earlier else earlier[-1]
        excluded=[r for r in opportunities if r['all_branches_ruled_out']]
        first_excluded=None if not excluded else excluded[0]
        analyses.append(dict(run=name,seed=row['seed'],controls=len(records),original_commands_identical=True,input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),original_sha256=hashlib.sha256(old_path.read_bytes()).hexdigest(),bounding_source=source,source_evidence=exact,source_stamp=stamp,first_acquired_control=acquired['control_number'],first_delivered_control=delivered['control_number'],first_owned_hypothesis_control=first_owned['control_number'],acquisition_time=raw_time,delivered_time=delivered['snapshot']['now'],hindsight_patch_history=patches,optimistic_earlier_recovery=opportunities,first_hypothetical_exclusion_control=None if first_excluded is None else first_excluded['control_number'],first_hypothetical_exclusion_seconds_before_acquisition=None if first_excluded is None else raw_time-first_excluded['now'],latest_optimistic_candidate_control=None if latest is None else latest['control_number'],latest_optimistic_candidate_seconds_before_acquisition=None if latest is None else raw_time-latest['now'],scope='Raw acquisition visibility is diagnostic only; controller receives delayed delivered scans. Terminal source ROI/early detection are hindsight counterfactuals, not an available online trigger. No risk retirement or flight certificate.'))
    result=dict(analyses=analyses,diagnostic_timing_valid=False)
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps([{k:r[k] for k in ['run','source_evidence','source_stamp','first_acquired_control','first_delivered_control','first_owned_hypothesis_control','latest_optimistic_candidate_control','latest_optimistic_candidate_seconds_before_acquisition']} for r in analyses]))

if __name__=='__main__':main()
