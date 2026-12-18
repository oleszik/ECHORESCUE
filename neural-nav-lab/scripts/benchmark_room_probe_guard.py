"""Matched room scan streams through unchanged v22 guards, no plant motion."""
import argparse,hashlib,json
from pathlib import Path
from types import SimpleNamespace
from time import perf_counter
from collections import Counter
import numpy as np
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
from echorescue_nav.geometry import raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_probe_sensor import BASE_RAYS,ProbePipeline,ProbeAttention
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_interval_safety import MappedShield


def main():
    p=argparse.ArgumentParser();p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--frames',type=int,default=60);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output directory')
    a.output.mkdir(parents=True);files=['echorescue_nav/room_probe_sensor.py','scripts/benchmark_room_probe_guard.py','echorescue_nav/room_interval_safety.py','echorescue_nav/robust_sensing.py'];identity=dict(seeds=[44010000000,48010000000],frames=a.frames,map_manifest_sha256=a.maps_sha256,source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in files},scope='Stationary measured pose, matched noisy/delayed scan streams, original v22 guards, evaluator-only actor truth; no counterfactual flight')
    (a.output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n');cases=[]
    for seed in identity['seeds']:
        data=layout(seed);prior=load_manifest(a.maps,a.maps_sha256,seed);static=np.array(data['boxes']);movers=[Mover.from_dict(d) for d in data['movers']];rotation=yaw_rotation(data['yaw']);body=BASE_RAYS@rotation.T
        for zone,position in [('first_room',np.array([1.7,5.,2.])),('middle_room',np.array([4.75,5.,2.]))]:
            clearance=float(np.linalg.norm(np.maximum(np.maximum(static[:,0]-position,position-static[:,1]),0.),axis=1).min())
            for occupied in [False,True]:
                b=SensorPipeline(seed,3);c=ProbePipeline(seed,3);attention=ProbeAttention();owners=[SimpleNamespace(prediction_acceleration=3.,proposed_control_plan=None),SimpleNamespace(prediction_acceleration=3.,proposed_control_plan=None)];guards=[MappedShield(o,prior) for o in owners];counts=Counter();records=[];previous=None
                for i in range(a.frames):
                    stamp=i*.1;bp=b.estimate(position,stamp);cp=c.estimate(position,stamp)
                    risks=[] if guards[1].forecast is None else list(guards[1].forecast.tracks);age=0. if previous is None else stamp-previous.stamp
                    extra,choice=attention.choose(stamp,cp,rotation,risks,age);truth=np.concatenate([static,[m.box(stamp) for m in movers]]) if occupied else static
                    raw=raycast(position,body,truth);eraw=raycast(position,extra@rotation.T,truth) if len(extra) else np.empty(0)
                    frames=[b.scan(stamp,bp,BASE_RAYS,raw,rotation,np.zeros(3)),c.scan(stamp,cp,np.vstack((BASE_RAYS,extra)),np.r_[raw,eraw],rotation,np.zeros(3))];previous=frames[1]
                    exact=frames[0].stamp==frames[1].stamp and np.array_equal(frames[0].ranges,frames[1].ranges[:len(BASE_RAYS)]) and np.array_equal(frames[0].rays,frames[1].rays[:len(BASE_RAYS)]) and np.array_equal(bp,cp)
                    holds=[];matched=[];times=[]
                    for owner,guard,frame in zip(owners,guards,frames):
                        owner.frame=frame;owner.estimated_pos=bp.copy();owner.sensor_age=stamp-frame.stamp;start=perf_counter();guard.observe(np.zeros(3));hold=False
                        if guard.engine is not None:
                            zero=np.zeros((1,18,3));r=guard.engine.evaluate(zero,np.zeros(3));valid,_,_,_=guard.admission(r,zero);hold=bool(guard.reserve_mask(valid,zero)[0])
                        times.append(perf_counter()-start);holds.append(hold)
                        actor_positions=[m.position(frame.stamp) for m in movers] if occupied else []
                        matched.append(bool(guard.forecast is not None and any(np.all(np.abs(q.centre[:2]-p[:2])<=np.maximum(q.half[:2],[.3,.3])+[.4,.4]) for q in guard.forecast.tracks for p in actor_positions)))
                    counts.update(scans=1,exact_prefix=int(exact),probe_scans=int(len(extra)>0),baseline_matched=int(matched[0]),candidate_matched=int(matched[1]),matched_regressions=int(matched[0] and not matched[1]),baseline_false_holds=int(not occupied and clearance>=1. and not holds[0]),candidate_false_holds=int(not occupied and clearance>=1. and not holds[1]))
                    records.append(dict(step=i,frame_stamp=frames[0].stamp,baseline_hold=holds[0],candidate_hold=holds[1],baseline_matched=matched[0],candidate_matched=matched[1],attention=choice,baseline_guard_seconds=times[0],candidate_guard_seconds=times[1]))
                row=dict(seed=seed,zone=zone,occupied=occupied,true_static_clearance_m=clearance,**dict(counts));cases.append(row);(a.output/f'{seed}-{zone}-{int(occupied)}.json').write_text(json.dumps(dict(summary=row,records=records),indent=2)+'\n');print(json.dumps(row),flush=True)
    totals={k:sum(r[k] for r in cases) for k in ['scans','exact_prefix','probe_scans','baseline_matched','candidate_matched','matched_regressions','baseline_false_holds','candidate_false_holds']};result=dict(identity=identity,cases=cases,totals=totals,passed=bool(totals['scans']==totals['exact_prefix'] and totals['matched_regressions']==0 and totals['candidate_false_holds']<=totals['baseline_false_holds']),scope='Warning proxy and hold diagnostics only, no mission qualification')
    (a.output/'results.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(totals),flush=True)
    return 0 if result['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
