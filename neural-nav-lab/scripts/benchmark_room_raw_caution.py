"""Paired component benchmark for raw-caution warnings; no flight permission."""
import argparse,json,hashlib,time
from pathlib import Path
import numpy as np
from echorescue_nav.room_sensor_discrimination_benchmark import sample_geometry,PROFILES,SCENES
from echorescue_nav.room_probe_sensor import BASE_RAYS
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_raw_caution import find_cue


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--trials',type=int,default=16);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    if not 1<=a.trials<=1000:raise ValueError('Trials must be 1..1000')
    start=time.perf_counter();records=[];seed=62026000000
    for profile in PROFILES:
        for view in ['stationary','lateral']:
            for scene in SCENES:
                geometry=sample_geometry(profile,view,scene)
                for sigma in [0.,.025,.05]:
                    for pose in [0.,.03,.06]:
                        for trial in range(a.trials):
                            base=np.random.default_rng(seed+trial);extra=np.random.default_rng(seed+100000+trial);bias=np.random.default_rng(seed+200000+trial).uniform(-pose,pose,3)
                            warning=body_cue=selected_body=visible=False;warning_frames=0
                            for g in geometry:
                                n=len(g['rays']);m=len(BASE_RAYS)
                                noise=np.r_[base.normal(0,1,m),extra.normal(0,1,n-m)]*sigma
                                dropout=np.r_[base.random(m)<.04,extra.random(n-m)<.04]
                                measured=np.clip(g['clean']+noise,0,10);measured[dropout]=10
                                position=g['origin']+bias
                                frame=ScanFrame(g['t'],position,g['rays'],measured,np.zeros(3))
                                cue=find_cue(frame,g['t'],position,np.array([7.,5.,2.]),g['static'],np.zeros(3),True)
                                warning|=bool(cue['count']);warning_frames+=int(bool(cue['count']));visible|=bool(g['actor_hit'].any())
                                if cue['count']:
                                    body_cue|=bool(g['actor_hit'][cue['indices']].any());selected_body|=bool(g['actor_hit'][cue['selected_index']])
                            records.append(dict(profile=profile,view=view,scene=scene,noise_sigma_m=sigma,pose_component_bound_m=pose,trial=trial,warning=warning,warning_frames=warning_frames,body_contributed_cue=body_cue,selected_body_cue=selected_body,actor_geometrically_sampled=visible))
    keys=['profile','view','scene','noise_sigma_m','pose_component_bound_m'];groups=[]
    for key in dict.fromkeys(tuple(r[k] for k in keys) for r in records):
        rows=[r for r in records if tuple(r[k] for k in keys)==key]
        groups.append(dict(zip(keys,key),sequences=len(rows),warning_sequences=sum(r['warning'] for r in rows),body_contributed_sequences=sum(r['body_contributed_cue'] for r in rows),selected_body_sequences=sum(r['selected_body_cue'] for r in rows),geometric_miss_sequences=sum(not r['actor_geometrically_sampled'] for r in rows) if key[2]!='static_edge' else None))
    out=dict(sequences=len(records),frames_per_sequence=8,trials=a.trials,seed=seed,groups=groups,records=records,elapsed_seconds=time.perf_counter()-start,scope='Offline warning-component benchmark with ideal ready map and uncompensated residual pose error, not runtime registration, complete tracker, latch, flight or safety qualification. Actor truth only attributes warning rays. Profile/view/scene geometries and trial seeds are paired, not independent samples.',source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/room_raw_caution.py','echorescue_nav/room_sensor_discrimination_benchmark.py','scripts/benchmark_room_raw_caution.py']})
    a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps({k:out[k] for k in ['sequences','trials','elapsed_seconds']}))

if __name__=='__main__':main()
