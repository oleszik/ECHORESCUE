"""Evaluator-only attribution of actor-warning regressions on measured streams."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.geometry import directions,raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
from echorescue_nav.room_provisional_robust_safety import RobustProvisionalShield
from echorescue_nav.room_background_patches_safety import PatchBackgroundShield
from echorescue_nav.room_face_safety import FaceBackgroundShield
seed=41009000003;scene=layout(seed);static=np.array(scene['boxes']);movers=[Mover.from_dict(m) for m in scene['movers']];centre=np.array([4.75,5.,2.]);pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
env=SimpleNamespace(prediction_acceleration=3.,sensor_age=0.,estimated_pos=centre.copy(),frame=None);guards=[RobustProvisionalShield(env),PatchBackgroundShield(env),FaceBackgroundShield(env)];records=[]
for i in range(120):
 stamp=i*.1;pos=centre+np.array([.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.]);rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2));boxes=np.concatenate([static,[m.box(stamp) for m in movers]])
 env.estimated_pos=pipe.estimate(pos,stamp);env.frame=pipe.scan(stamp,env.estimated_pos,rays,raycast(pos,rays@rot.T,boxes),rot,np.zeros(3));env.sensor_age=stamp-env.frame.stamp
 for g in guards:g.observe(np.zeros(3))
 def matched(q):return any(np.all(np.abs(q.centre-m.position(q.stamp))<=m.half+.2) for m in movers)
 def risks(g):return [] if g.forecast is None else g.forecast.tracks
 flags=[any(matched(q) for q in risks(g)) for g in guards]
 if flags[0] and not flags[-1]:
  g=guards[-1]
  records.append(dict(step=i,stamp=stamp,frame_stamp=env.frame.stamp,baseline_patch_face_matched=flags,baseline_matching_risks=[dict(centre=q.centre.tolist(),stamp=q.stamp,retained=q.retained) for q in risks(guards[0]) if matched(q)],face_suppressed=g.background_suppressed,patch_suppressed=guards[1].background_suppressed,states=[dict(centre=s.centre.tolist(),moving=s.moving,history=[(t,p.tolist()) for t,p in s.history]) for s in g.provisional_bank.states]))
p=Path('results/room-faces/coverage-diagnostic.json');p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(dict(seed=seed,scope='Evaluator actor matching only; identical sensor stream, no truth passed to guards',misses=records),indent=2)+'\n');print(json.dumps(dict(misses=len(records),attribution=[dict(step=r['step'],matched=r['baseline_patch_face_matched'],face_suppressed=r['face_suppressed']) for r in records]),indent=2))
