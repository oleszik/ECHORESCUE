"""Hypothetical launch-at-rest snapshots and independent actor controls.

World geometry is used only by the sensor adapter and evaluator. Attribution
labels never enter preflight or either of the two equivalent flight guards.
"""
import argparse,collections,hashlib,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.geometry import directions,raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
from echorescue_nav.room_fast_safety import FastStrictFaceShield
from echorescue_nav.room_launch_admission import pack,evaluate
from echorescue_nav.room_owned_observations import OwnedObservations
from echorescue_nav.room_patch_validation import attribute_patch
from scripts.benchmark_room_fast import equivalent

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--seed',type=int,default=49009000000);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    a.output.mkdir(exist_ok=True,parents=True)
    if (a.output/'identity.json').exists():raise ValueError('Use an empty output directory')
    card=json.loads(Path('experiments/room_preflight_development_1/candidate.json').read_text())
    for n,h in card['source_sha256'].items():
        assert hashlib.sha256(Path(n).read_bytes()).hexdigest()==h,n
        dst=a.output/'source_snapshot'/n;dst.parent.mkdir(exist_ok=True,parents=True);dst.write_bytes(Path(n).read_bytes())
    (a.output/'identity.json').write_text(json.dumps(dict(source_sha256=card['source_sha256'],seeds=list(range(a.seed,a.seed+4)),frames=120,scope=__doc__),indent=2)+'\n')
    total=collections.Counter();cases=[]
    for seed in range(a.seed,a.seed+4):
        scene=layout(seed);static=np.array(scene['boxes']);movers=[Mover.from_dict(m) for m in scene['movers']]
        for zone,centre in [('first_room',np.array([1.7,5.,2.])),('middle_room',np.array([4.75,5.,2.]))]:
            for occupied in [False,True]:
                pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
                env=SimpleNamespace(prediction_acceleration=3.,sensor_age=0.,estimated_pos=centre.copy(),frame=None,proposed_control_plan=None)
                guards=[FastStrictFaceShield(env),FastStrictFaceShield(env)];owner=OwnedObservations();counts=collections.Counter();records=[]
                for i in range(120):
                    stamp=i*.1;pos=centre+[.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.];rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2))
                    moving_boxes=np.array([m.box(stamp) for m in movers]) if occupied else np.empty((0,2,3));boxes=np.concatenate([static,moving_boxes])
                    env.estimated_pos=pipe.estimate(pos,stamp);env.frame=pipe.scan(stamp,env.estimated_pos,rays,raycast(pos,rays@rot.T,boxes),rot,np.zeros(3));env.sensor_age=stamp-env.frame.stamp
                    guards[0].filter(np.zeros(3),np.zeros(3))
                    preflight=evaluate(pack(env.frame,env.estimated_pos,np.zeros(3),env.sensor_age))
                    guards[1].filter(np.zeros(3),np.zeros(3));differences=equivalent(*guards);assert not differences,(seed,zone,occupied,i,differences)
                    if occupied:
                        gap=np.maximum(np.maximum(moving_boxes[:,0]-pos,pos-moving_boxes[:,1]),0.);near=bool(np.min(np.linalg.norm(gap,axis=1))<=1.)
                    else:near=False
                    def matched(g):return bool(occupied and g.forecast is not None and any(np.all(np.abs(q.centre-m.position(q.stamp))<=m.half+.2) for q in g.forecast.tracks for m in movers))
                    labels=collections.Counter()
                    for q in owner.observe(guards[1],env.frame):
                        actor_boxes=np.array([m.box(q['stamp']) for m in movers]) if occupied else np.empty((0,2,3))
                        labels[attribute_patch(q['patch'],static,actor_boxes)['label']]+=1
                    row=dict(step=i,stamp=stamp,preflight_admitted=preflight['admitted'],preflight_reason=preflight['reason'],exact_guard_state=True,baseline_actor_warning=matched(guards[0]),shadow_actor_warning=matched(guards[1]),near_actor=near,patch_labels=dict(labels))
                    records.append(row);counts.update(frames=1,admitted=int(preflight['admitted']),refused=int(not preflight['admitted']),guard_exact=1,baseline_actor_warning=int(row['baseline_actor_warning']),shadow_actor_warning=int(row['shadow_actor_warning']),near_actor=int(near),near_actor_admitted=int(near and preflight['admitted']))
                    counts.update({'patch_'+k:v for k,v in labels.items()})
                case=dict(seed=seed,zone=zone,occupied=occupied,**dict(counts));cases.append(case);total.update(counts)
                (a.output/f'{seed}-{zone}-{int(occupied)}.json').write_text(json.dumps(dict(summary=case,frames=records),indent=2)+'\n');print(json.dumps(case),flush=True)
    verdict=dict(**dict(total),sequences=len(cases),passed=total['frames']==1920 and total['guard_exact']==1920 and total['baseline_actor_warning']==total['shadow_actor_warning'] and total['near_actor']>0 and total['near_actor_admitted']==0 and total['patch_moving_supported']>0)
    (a.output/'verdict.json').write_text(json.dumps(verdict,indent=2)+'\n');print(json.dumps(verdict),flush=True)
    return 0 if verdict['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
