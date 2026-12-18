"""Matched scan-stream perception controls; no flight qualification."""
import argparse,collections,hashlib,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.geometry import directions,raycast,swept_collision
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
from echorescue_nav.room_provisional_robust_safety import RobustProvisionalShield as ReserveShield
from echorescue_nav.room_face_strict_safety import StrictFaceBackgroundShield as ProvisionalShield
from echorescue_nav.training import atomic_json

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);ap.add_argument('--frames',type=int,default=120);ap.add_argument('--seed',type=int,default=36009000000);a=ap.parse_args()
 a.output.mkdir(exist_ok=True,parents=True)
 if (a.output/'identity.json').exists():raise ValueError('Use a new output directory')
 sources=dict(json.loads(Path('experiments/room_reserve_development_1/candidate.json').read_text())['source_sha256'])
 for name in ['echorescue_nav/room_face_strict_safety.py','scripts/benchmark_room_faces_strict.py','tests/test_room_faces_strict.py','echorescue_nav/room_face_memory.py','echorescue_nav/room_face_safety.py','scripts/benchmark_room_faces.py','tests/test_room_faces.py','echorescue_nav/room_provisional_tracking.py','echorescue_nav/room_provisional_safety.py','scripts/benchmark_room_background_patches.py','echorescue_nav/room_background_memory.py','echorescue_nav/room_background_safety.py','tests/test_room_background.py','echorescue_nav/room_background_patches_safety.py','tests/test_room_background_patches.py','echorescue_nav/room_provisional_settled_tracking.py','echorescue_nav/room_provisional_settled_safety.py','tests/test_room_provisional_settled.py','echorescue_nav/room_provisional_wall_tracking.py','echorescue_nav/room_provisional_wall_safety.py','tests/test_room_provisional_wall.py','echorescue_nav/room_provisional_temporal_tracking.py','echorescue_nav/room_provisional_temporal_safety.py','tests/test_room_provisional_temporal.py','echorescue_nav/room_provisional_angular_tracking.py','echorescue_nav/room_provisional_angular_safety.py','tests/test_room_provisional_angular.py','echorescue_nav/room_provisional_jitter_tracking.py','echorescue_nav/room_provisional_jitter_safety.py','tests/test_room_provisional_jitter.py','experiments/room_provisional_jitter_fixture_1/static-history.json','experiments/room_provisional_jitter_fixture_1/static-history-tail.json','echorescue_nav/room_provisional_robust_tracking.py','echorescue_nav/room_provisional_robust_safety.py','tests/test_room_provisional_robust.py','tests/test_room_provisional.py']:sources[name]=hashlib.sha256(Path(name).read_bytes()).hexdigest()
 for name,h in sources.items():
  assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==h,name
  dst=a.output/'source_snapshot'/name;dst.parent.mkdir(exist_ok=True,parents=True);dst.write_bytes(Path(name).read_bytes())
 identity=dict(source_sha256=sources,seeds=list(range(a.seed,a.seed+4)),frames=a.frames,dt=.1,scope='Background-memory scan diagnostic; robust provisional baseline; identical inputs; no plant dynamics. Static-hold counterfactual uses measured geometry only. Moving matched-risk coverage must not regress.')
 atomic_json(a.output/'identity.json',identity);results=[]
 for seed in identity['seeds']:
  scene=layout(seed);static=np.array(scene['boxes']);movers=[Mover.from_dict(m) for m in scene['movers']]
  for zone,centre in [('first_room',np.array([1.7,5.,2.])),('middle_room',np.array([4.75,5.,2.]))]:
   for moving in [False,True]:
    pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
    env=SimpleNamespace(prediction_acceleration=3.,sensor_age=0.,estimated_pos=centre.copy(),frame=None)
    guards=[ReserveShield(env),ProvisionalShield(env)];counts=collections.Counter();records=[]
    def matched(q):return moving and any(np.all(np.abs(q.centre-m.position(q.stamp))<=m.half+.2) for m in movers)
    for i in range(a.frames):
     stamp=i*.1;pos=centre+np.array([.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.]);assert not swept_collision(pos,pos,static,.22)
     rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2));boxes=np.concatenate([static,[m.box(stamp) for m in movers]]) if moving else static
     env.estimated_pos=pipe.estimate(pos,stamp);env.frame=pipe.scan(stamp,env.estimated_pos,rays,raycast(pos,rays@rot.T,boxes),rot,np.zeros(3));env.sensor_age=stamp-env.frame.stamp
     for g in guards:g.observe(np.zeros(3))
     base,new=guards;extra=new.provisional_hypotheses
     br=[] if base.forecast is None else base.forecast.tracks;nr=[] if new.forecast is None else new.forecast.tracks
     holds=[];static_eligible=False
     for g in guards:
      if g.engine is None:holds.append(None);continue
      zero=np.zeros((18,3));result=g.engine.evaluate(zero,np.zeros(3));holds.append(bool(g.engine.valid(result,zero,g.cap)[0]))
     if base.forecast is not None:
      f=base.forecast;static_bound=float(np.minimum(f.position,[10.,10.,4.]-f.position).min())
      if f.point_tree is not None:static_bound=min(static_bound,float(f.point_tree.query(np.zeros(3))[0]))
      static_eligible=static_bound>=.65 and all(h is not None for h in holds)
     if not moving:
      counts.update(static_hold_eligible=int(static_eligible),baseline_false_hold=int(static_eligible and not holds[0]),candidate_false_hold=int(static_eligible and not holds[1]),baseline_tail_false_hold=int(i>=20 and static_eligible and not holds[0]),candidate_tail_false_hold=int(i>=20 and static_eligible and not holds[1]))
     persistent=any(q.visible and q.observed_span>=1.5-1e-8 for q in extra)
     counts.update(scans=1,baseline_confirmed=int(base.confirmed_count>0),candidate_confirmed=int(new.confirmed_count>0),baseline_raw_hazard_scans=int(bool(base.cloud_hazards)),candidate_raw_hazard_scans=int(bool(new.cloud_hazards)),provisional_scans=int(bool(extra)),provisional_tail_scans=int(i>=a.frames-40 and bool(extra)),persistent_provisional_scans=int(persistent),baseline_matched_risk_scans=int(any(matched(q) for q in br)),candidate_matched_risk_scans=int(any(matched(q) for q in nr)),provisional_matched_scans=int(any(matched(q) for q in extra)))
     records.append(dict(static_hold_eligible=static_eligible,baseline_hold=holds[0],candidate_hold=holds[1],background_suppressed=len(new.background_suppressed),background_cells=len(new.background.cells),step=i,stamp=stamp,provisional=new.provisional_count,persistent=persistent,provisional_observed_spans=[q.observed_span for q in extra],baseline_matched=any(matched(q) for q in br),candidate_matched=any(matched(q) for q in nr)))
    first=lambda key:next((r['stamp'] for r in records if r[key]),None)
    row=dict(seed=seed,zone=zone,occupants=moving,**dict(counts),first_baseline_matched=first('baseline_matched'),first_candidate_matched=first('candidate_matched'))
    results.append(row);atomic_json(a.output/f'{seed}-{zone}-{int(moving)}.json',dict(summary=row,frames=records));print(json.dumps(row),flush=True)
 static=[r for r in results if not r['occupants']];positive=[r for r in results if r['occupants'] and r['zone']=='middle_room']
 verdict=dict(complete=len(results)==16,static_scans=sum(r['scans'] for r in static),static_confirmed_scans=sum(r['candidate_confirmed'] for r in static),static_raw_hazard_scans=sum(r['candidate_raw_hazard_scans'] for r in static),static_provisional_scans=sum(r['provisional_scans'] for r in static),static_tail_provisional_scans=sum(r['provisional_tail_scans'] for r in static),static_persistent_provisional_scans=sum(r['persistent_provisional_scans'] for r in static),positive_sequences=len(positive),positive_sequences_with_matched_risks=sum(r['candidate_matched_risk_scans']>0 for r in positive))
 verdict['baseline_static_false_holds']=sum(r['baseline_false_hold'] for r in static)
 verdict['candidate_static_false_holds']=sum(r['candidate_false_hold'] for r in static)
 verdict['baseline_tail_false_holds']=sum(r['baseline_tail_false_hold'] for r in static)
 verdict['candidate_tail_false_holds']=sum(r['candidate_tail_false_hold'] for r in static)
 verdict['static_hold_nonregression']=all(r['candidate_false_hold']<=r['baseline_false_hold'] for r in static)
 verdict['positive_no_regression']=all(r['candidate_matched_risk_scans']>=r['baseline_matched_risk_scans'] and r['first_candidate_matched'] is not None and (r['first_baseline_matched'] is None or r['first_candidate_matched']<=r['first_baseline_matched']) for r in positive)
 verdict['passed']=verdict['static_hold_nonregression'] and verdict['positive_no_regression'] and verdict['candidate_static_false_holds']<verdict['baseline_static_false_holds'] and verdict['complete'] and verdict['static_confirmed_scans']==0 and verdict['static_raw_hazard_scans']==0 and verdict['static_persistent_provisional_scans']==0 and verdict['positive_sequences_with_matched_risks']==len(positive)
 atomic_json(a.output/'summary.json',dict(identity=identity,cases=results));atomic_json(a.output/'verdict.json',verdict);print(json.dumps(verdict),flush=True)
 return 0 if verdict['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
