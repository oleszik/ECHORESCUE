"""Paired measured-stream equivalence and timing; no physical mission claims."""
import argparse,hashlib,json,time
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.geometry import directions,raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
from echorescue_nav.room_face_strict_safety import StrictFaceBackgroundShield
from echorescue_nav.room_fast_safety import FastStrictFaceShield

def same(a,b):
    if isinstance(a,np.ndarray):return isinstance(b,np.ndarray) and np.array_equal(a,b,equal_nan=True)
    if isinstance(a,(list,tuple,deque)):return len(a)==len(b) and all(same(x,y) for x,y in zip(a,b))
    if isinstance(a,dict):return a.keys()==b.keys() and all(same(a[k],b[k]) for k in a)
    if hasattr(a,'__dict__'):return hasattr(b,'__dict__') and same(vars(a),vars(b))
    if isinstance(a,(float,np.floating)) and np.isnan(a):return bool(np.isnan(b))
    return bool(a==b)

def equivalent(a,b):
    fields=['tracker','provisional_hypotheses','background_suppressed','cloud_hazards',
            'last_command','selected_plan','plan_positions','certified','cap','anchor',
            'admission_kind','admission_terminal_bound','admission_anchor_error',
            'last_clearance','normal_clearance','loss_clearance','terminal_clearance',
            'terminal_speed','provisional_count','confirmed_count','uncertain_count','retained_count']
    failed=[k for k in fields if not same(getattr(a,k),getattr(b,k))]
    if not same(a.provisional_bank.states,b.provisional_bank.states):failed.append('provisional_states')
    if (a.forecast is None)!=(b.forecast is None):failed.append('forecast_available')
    elif a.forecast is not None:
        for k in ['points','tracks','position','now']:
            if not same(getattr(a.forecast,k),getattr(b.forecast,k)):failed.append('forecast_'+k)
    return failed

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--seed',type=int,default=46009000000);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    if (a.output/'identity.json').exists():raise ValueError('Use an empty output directory')
    card=json.loads(Path('experiments/room_fast_development_1/candidate.json').read_text())
    for n,h in card['source_sha256'].items():
        assert hashlib.sha256(Path(n).read_bytes()).hexdigest()==h,n
        dst=a.output/'source_snapshot'/n;dst.parent.mkdir(parents=True,exist_ok=True);dst.write_bytes(Path(n).read_bytes())
    (a.output/'identity.json').write_text(json.dumps(dict(source_sha256=card['source_sha256'],seeds=list(range(a.seed,a.seed+4)),frames=120,scope='Identical noisy/delayed scan streams and requests; compare complete tracker state, risk forecasts and selected controls; timing excludes comparison work; no plant dynamics'),indent=2)+'\n')
    all_records=[];summaries=[]
    for seed in range(a.seed,a.seed+4):
        scene=layout(seed);static=np.array(scene['boxes']);movers=[Mover.from_dict(m) for m in scene['movers']]
        for zone,centre in [('first_room',np.array([1.7,5.,2.])),('middle_room',np.array([4.75,5.,2.]))]:
            for occupied in [False,True]:
                pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
                env=SimpleNamespace(prediction_acceleration=3.,sensor_age=0.,estimated_pos=centre.copy(),frame=None,proposed_control_plan=None)
                guards=[StrictFaceBackgroundShield(env),FastStrictFaceShield(env)];records=[]
                for i in range(120):
                    stamp=i*.1;pos=centre+[.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.];rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2))
                    boxes=np.concatenate([static,[m.box(stamp) for m in movers]]) if occupied else static
                    env.estimated_pos=pipe.estimate(pos,stamp);env.frame=pipe.scan(stamp,env.estimated_pos,rays,raycast(pos,rays@rot.T,boxes),rot,np.zeros(3));env.sensor_age=stamp-env.frame.stamp
                    velocity=np.array([.06*np.cos(stamp*.4),.105*np.cos(stamp*.3),0.]);request=np.array([.25,.1*np.sin(stamp),.05*np.cos(stamp)])
                    elapsed=[0.,0.]
                    for j in ([0,1] if i%2==0 else [1,0]):
                        start=time.perf_counter();guards[j].filter(request,velocity);elapsed[j]=time.perf_counter()-start
                    failures=equivalent(*guards)
                    records.append(dict(step=i,frame_stamp=env.frame.stamp,legacy_seconds=elapsed[0],fast_seconds=elapsed[1],equal=not failures,failures=failures,risks=guards[0].track_count,certified=guards[0].certified))
                    if failures:raise AssertionError((seed,zone,occupied,i,failures))
                summary=dict(seed=seed,zone=zone,occupied=occupied,frames=len(records),all_exact=all(r['equal'] for r in records))
                for j,name in enumerate(['legacy','fast']):
                    times=np.array([r[name+'_seconds'] for r in records]);summary[name+'_median_ms']=float(np.median(times)*1000);summary[name+'_p95_ms']=float(np.quantile(times,.95)*1000)
                (a.output/f'{seed}-{zone}-{int(occupied)}.json').write_text(json.dumps(dict(summary=summary,frames=records),indent=2)+'\n')
                all_records.extend(records);summaries.append(summary);print(json.dumps(summary),flush=True)
    old=np.array([r['legacy_seconds'] for r in all_records]);new=np.array([r['fast_seconds'] for r in all_records])
    verdict=dict(frames=len(all_records),sequences=len(summaries),exact=sum(r['equal'] for r in all_records),passed=len(all_records)==1920 and all(r['equal'] for r in all_records),legacy_median_ms=float(np.median(old)*1000),fast_median_ms=float(np.median(new)*1000),legacy_p95_ms=float(np.quantile(old,.95)*1000),fast_p95_ms=float(np.quantile(new,.95)*1000),paired_total_speedup=float(old.sum()/new.sum()))
    (a.output/'verdict.json').write_text(json.dumps(verdict,indent=2)+'\n');print(json.dumps(verdict),flush=True)
if __name__=='__main__':main()
