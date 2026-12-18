import argparse,json,time
from pathlib import Path
import numpy as np
import torch
from echorescue_nav.training import recover,atomic_json
from echorescue_nav.selected_search import DenseSafetyEnv
p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--episodes',type=int,default=50)
p.add_argument('--seed',type=int,default=20000);p.add_argument('--clearance',type=float,default=.4)
p.add_argument('--out',required=True);p.add_argument('--shield',choices=['baseline','predictive'],default='predictive');a=p.parse_args()
torch.set_num_threads(2);model,meta=recover(a.run);results=[]
for level in range(3):
 if a.shield=='baseline':
  from echorescue_nav.env import NavigationEnv
  env=NavigationEnv(sensors=meta['config']['sensors'],difficulty=level)
 else:
  env=DenseSafetyEnv(sensors=meta['config']['sensors'],difficulty=level,clearance=a.clearance)
 rows=[];start=time.monotonic()
 for i in range(a.episodes):
  obs,_=env.reset(seed=a.seed+i)
  for _ in range(env.max_steps):
   action,_=model.predict(obs,deterministic=True);obs,_,term,trunc,info=env.step(action)
   if term or trunc:break
  rows.append(dict(seed=a.seed+i,**info))
 result=dict(level=level,success_rate=float(np.mean([r['success'] for r in rows])),collision_rate=float(np.mean([r['collision'] for r in rows])),seconds=time.monotonic()-start,rows=rows)
 results.append(result);print(json.dumps({k:v for k,v in result.items() if k!='rows'}),flush=True)
 atomic_json(a.out,dict(run=a.run,shield=a.shield,clearance=a.clearance,episodes=a.episodes,scene_seed=a.seed,results=results))
