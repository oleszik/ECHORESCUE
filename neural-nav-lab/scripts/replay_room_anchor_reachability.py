"""Recompute risk-only bounds from immutable snapshots and audit v32 equality."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_anchor_reachability import assess


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    rows=[]
    for name in ['comparison','blocker']:
        path=a.results/name/'mission-results.json';row=json.loads(path.read_text())[0]
        old_path=Path('results/room-return-region')/name/'mission-results.json';old=json.loads(old_path.read_text())[0]
        if [t['safe_command'] for t in row['control_trace']] != [t['safe_command'] for t in old['control_trace']]:raise ValueError('Diagnostic commands changed')
        records=row['anchor_reachability_records']
        if len(records)!=len(row['control_trace']):raise ValueError('Unexpected independent observation count')
        for record,t in zip(records,row['control_trace']):
            if record['control_number']!=t['step'] or record['certified']!=t['admission_certified']:raise ValueError('Trace alignment differs')
            if 'snapshot' not in record:continue
            s=record['snapshot'];risks=[Risk(np.array(q['centre']),np.array(q['half']),np.array(q['velocity']),q['stamp'],q['uncertain'],q['retained']) for q in s['tracks']]
            engine=AdmissionForecast(MotionForecast(s['position'],s['now'],np.empty((0,3)),risks,[],s['acceleration'],s['unknown_speed']))
            anchor=None if record['anchor'] is None else np.array(record['anchor'])
            recomputed=assess(engine,record['velocity'],record['cap'],anchor)
            if json.dumps(recomputed,sort_keys=True)!=json.dumps(record['assessment'],sort_keys=True):raise ValueError('Risk-bound replay differs')
            if recomputed['all_admission_branches_ruled_out'] and record['certified']:raise ValueError('Exclusion contradicts certified executed plan')
        losses=[r for r in records if r['anchor_loss_transition']]
        exclusions=[r for r in records if r.get('assessment',{}).get('all_admission_branches_ruled_out')]
        selected=[]
        for loss in losses:
            index=records.index(loss);before=None if index==0 else records[index-1]
            h=loss.get('refuge_history',[])
            selected.append(dict(control_number=loss['control_number'],certified=loss['certified'],assessment=loss.get('assessment'),risk_count=len(loss.get('snapshot',{}).get('tracks',[])),retained_refuge_history_count=len(h),history_within_1m=sum(x['distance_m']<=1. for x in h),history_reserve_at_least_point65=sum(x['reserve_m']>=.65 for x in h),history_valid_both=sum(x['distance_m']<=1. and x['reserve_m']>=.65 for x in h),previous_control=None if before is None else dict(control_number=before['control_number'],certified=before['certified'],active_anchor=before['anchor'] is not None,risk_count=len(before.get('snapshot',{}).get('tracks',[])),new_refuge_upper_bound_m=before.get('assessment',{}).get('new_refuge',{}).get('upper_bound_m'))))
        rows.append(dict(run=name,seed=row['seed'],controls=len(records),original_commands_identical=True,replayed_snapshots=sum('snapshot' in r for r in records),first_anchor_loss=None if not losses else losses[0]['control_number'],first_all_branches_ruled_out=None if not exclusions else exclusions[0]['control_number'],excluded_certified_controls=0,anchor_losses=selected,input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),original_sha256=hashlib.sha256(old_path.read_bytes()).hexdigest(),diagnostic_timing_valid=False))
    out=dict(analyses=rows,scope='Offline necessary-condition bound under the frozen measured-state guard model; no physical collision inevitability or global mission impossibility claim.')
    a.output.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n');print(json.dumps(out,allow_nan=False))

if __name__=='__main__':main()
