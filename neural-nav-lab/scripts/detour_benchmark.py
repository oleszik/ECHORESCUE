"""Deliberately obstructed development cases, not a randomized qualification."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.selected import load_selected
from echorescue_nav.selected_search import DenseSafetyEnv
from echorescue_nav.geometry import room_boxes,swept_collision

model,card=load_selected()
cases=[dict(name='two_direct_blocks',blocks=[[[3.6,4.2,1.0],[4.4,5.8,2.6]],[[5.6,4.2,1.0],[6.4,5.8,2.6]]]),
       dict(name='wide_full_height_barrier',blocks=[[[4.6,3.5,0.],[5.4,6.5,4.]]]),
       dict(name='offset_doorway',blocks=[[[4.6,0.,0.],[5.4,6.5,4.]],[[4.6,8.5,0.],[5.4,10.,4.]]])]
results=[]
for case in cases:
 env=DenseSafetyEnv(sensors='lidar',difficulty=0,clearance=.6);env.reset(seed=7)
 start=np.array([1.2,5.,1.8]);goal=np.array([8.5,5.,1.8]);blocks=np.array(case['blocks'])
 env.pos=start.copy();env.goal=goal;env.boxes=np.concatenate((room_boxes(env.size),blocks));obs=env._observe()
 blockers=sum(swept_collision(start,goal,box[None]) for box in blocks)
 assert blockers>0
 path=[]
 for _ in range(env.max_steps):
  action,_=model.predict(obs,deterministic=True);obs,_,term,trunc,info=env.step(action);path.append(env.pos.tolist())
  if term or trunc:break
 result=dict(case=case['name'],straight_path_blockers=blockers,blocks=case['blocks'],**info,path=path)
 results.append(result);print({k:v for k,v in result.items() if k not in ('path','blocks')},flush=True)
Path('benchmarks/detour_development_results.json').write_text(json.dumps(results,indent=2))
