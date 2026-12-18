"""Read-only benchmark summary; reports residual alarms, not tracker detection."""
import argparse,json,hashlib
from pathlib import Path


def main():
    p=argparse.ArgumentParser();p.add_argument('--input',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    r=json.loads(a.input.read_text());groups=r['groups']
    representative=[g for g in groups if g['noise_sigma_m']==.025 and g['pose_component_bound_m']==.03]
    clean=[g for g in groups if g['noise_sigma_m']==0 and g['pose_component_bound_m']==0]
    lookup={(x['profile'],x['view'],x['noise_sigma_m'],x['pose_component_bound_m'],x['trial']):x for x in r['records'] if x['scene']=='static_edge'}
    paired=[]
    for profile in ['baseline','responsive15','dense117']:
        for view in ['stationary','lateral']:
            rr=[x for x in r['records'] if x['profile']==profile and x['view']==view and x['noise_sigma_m']==.025 and x['pose_component_bound_m']==.03 and x['scene']=='thin_crossing']
            flags=[(x,lookup[(profile,view,.025,.03,x['trial'])]) for x in rr]
            paired.append(dict(profile=profile,view=view,sequences=len(rr),actor_alarm_without_static_alarm=sum(x['alarm'] and not s['alarm'] for x,s in flags),both_actor_and_static_alarm=sum(x['alarm'] and s['alarm'] for x,s in flags),actor_without_alarm=sum(not x['alarm'] for x,s in flags)))
    out=dict(input_sha256=hashlib.sha256(a.input.read_bytes()).hexdigest(),sequences=r['sequences'],frames=r['sequences']*r['frames_per_sequence'],representative_groups=representative,clean_groups=clean,paired_residual_alarms=paired,age_sensitivity=r['age_sensitivity'],scope='Component-level paired residual alarms and geometric sampling only; no full tracker or safety qualification. Shared trial seeds across treatments are not independent samples.')
    a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps({k:out[k] for k in ['sequences','frames','paired_residual_alarms']}))

if __name__=='__main__':main()
