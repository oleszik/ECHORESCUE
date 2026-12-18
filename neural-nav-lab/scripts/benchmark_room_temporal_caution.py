"""Compare three temporal warning scores on the exact paired raw-cue trials."""
import argparse,json,hashlib,time
from pathlib import Path
import numpy as np
from echorescue_nav.room_sensor_discrimination_benchmark import sample_geometry,PROFILES,SCENES
from echorescue_nav.room_probe_sensor import BASE_RAYS
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_raw_caution import find_cue
from echorescue_nav.room_temporal_caution import TemporalCaution

CONFIGS={'two_frames':(2,.4,0.),'three_frames':(3,.4,0.),'decay_1p5':(2,.4,1.5)}

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--trials',type=int,default=16);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    if not 1<=a.trials<=1000:raise ValueError('Trials must be 1..1000')
    records=[];seed=62026000000;start=time.perf_counter()
    for profile in PROFILES:
        for view in ['stationary','lateral']:
            for scene in SCENES:
                geometry=sample_geometry(profile,view,scene)
                for sigma in [0.,.025,.05]:
                    for pose in [0.,.03,.06]:
                        for trial in range(a.trials):
                            base=np.random.default_rng(seed+trial);extra=np.random.default_rng(seed+100000+trial);bias=np.random.default_rng(seed+200000+trial).uniform(-pose,pose,3)
                            filters={name:TemporalCaution(*args) for name,args in CONFIGS.items()}
                            stats={name:dict(warning=False,warning_frames=0,body_contributed_cue=False,selected_body_cue=False,actor_geometrically_sampled=False,first_warning_s=None,first_body_warning_s=None) for name in ['raw',*CONFIGS]}
                            for g in geometry:
                                n=len(g['rays']);m=len(BASE_RAYS)
                                noise=np.r_[base.normal(0,1,m),extra.normal(0,1,n-m)]*sigma
                                dropout=np.r_[base.random(m)<.04,extra.random(n-m)<.04]
                                measured=np.clip(g['clean']+noise,0,10);measured[dropout]=10
                                position=g['origin']+bias;frame=ScanFrame(g['t'],position,g['rays'],measured,np.zeros(3))
                                raw=find_cue(frame,g['t'],position,np.array([7.,5.,2.]),g['static'],np.zeros(3),True)
                                cues={'raw':raw,**{name:f.update(frame,g['t'],g['static'],np.zeros(3),raw) for name,f in filters.items()}}
                                for name,cue in cues.items():
                                    s=stats[name];s['actor_geometrically_sampled']|=bool(g['actor_hit'].any())
                                    if not cue['count']:continue
                                    s['warning']=True;s['warning_frames']+=1
                                    if s['first_warning_s'] is None:s['first_warning_s']=g['t']
                                    body=bool(g['actor_hit'][cue['indices']].any());s['body_contributed_cue']|=body;s['selected_body_cue']|=bool(g['actor_hit'][cue['selected_index']])
                                    if body and s['first_body_warning_s'] is None:s['first_body_warning_s']=g['t']
                            for name,s in stats.items():
                                first=stats['raw']['first_body_warning_s'];s['added_body_warning_delay_s']=None if first is None or s['first_body_warning_s'] is None else s['first_body_warning_s']-first
                                records.append(dict(profile=profile,view=view,scene=scene,noise_sigma_m=sigma,pose_component_bound_m=pose,trial=trial,score=name,**s))
    keys=['profile','view','scene','noise_sigma_m','pose_component_bound_m','score'];groups=[]
    for key in dict.fromkeys(tuple(r[k] for k in keys) for r in records):
        rows=[r for r in records if tuple(r[k] for k in keys)==key];delays=[r['added_body_warning_delay_s'] for r in rows if r['added_body_warning_delay_s'] is not None]
        groups.append(dict(zip(keys,key),sequences=len(rows),warning_sequences=sum(r['warning'] for r in rows),body_contributed_sequences=sum(r['body_contributed_cue'] for r in rows),selected_body_sequences=sum(r['selected_body_cue'] for r in rows),geometric_miss_sequences=sum(not r['actor_geometrically_sampled'] for r in rows) if key[2]!='static_edge' else None,mean_added_body_warning_delay_s=None if not delays else float(np.mean(delays)),max_added_body_warning_delay_s=None if not delays else float(max(delays))))
    # The raw comparator must reproduce the frozen single-frame experiment.
    parent=json.loads(Path('results/room-raw-caution/benchmark.json').read_text())
    index={(r['profile'],r['view'],r['scene'],r['noise_sigma_m'],r['pose_component_bound_m'],r['trial']):r for r in parent['records']}
    for r in records:
        if r['score']!='raw':continue
        old=index[tuple(r[k] for k in ['profile','view','scene','noise_sigma_m','pose_component_bound_m','trial'])]
        for key in ['warning','warning_frames','body_contributed_cue','selected_body_cue','actor_geometrically_sampled']:
            if r[key]!=old[key]:raise ValueError('Frozen raw comparator differs: '+key)
    out=dict(sequences=len(records)//4,score_sequences=len(records),frames_per_sequence=8,trials=a.trials,seed=seed,groups=groups,records=records,configs=CONFIGS,elapsed_seconds=time.perf_counter()-start,raw_parent_sha256=hashlib.sha256(Path('results/room-raw-caution/benchmark.json').read_bytes()).hexdigest(),raw_comparator_exact=True,scope='Offline source-local warning score comparison, not object classification, risk retirement or flight qualification. Truth only attributes rays. Repeated geometries/paired seeds are not independent samples. Ideal map readiness; runtime registration and delayed delivery are not benchmarked.',source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/room_temporal_caution.py','echorescue_nav/room_raw_caution.py','scripts/benchmark_room_temporal_caution.py']})
    a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n');print(json.dumps({k:out[k] for k in ['sequences','score_sequences','elapsed_seconds','raw_comparator_exact']}))

if __name__=='__main__':main()
