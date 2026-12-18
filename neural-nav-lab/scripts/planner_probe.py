import argparse,json,time
from pathlib import Path
import numpy as np
from echorescue_nav.mapping import PlannedAgent
from echorescue_nav.detour_scenes import DetourEnv,FAMILIES
from echorescue_nav.selected import load_selected
p=argparse.ArgumentParser();p.add_argument('--episodes',type=int,default=3);p.add_argument('--seed',type=int,default=1000)
p.add_argument('--controller',choices=['pd','old'],default='pd');p.add_argument('--out',default='runs/detour_v3/planner_probe.json');a=p.parse_args()
model=None if a.controller=='pd' else load_selected()[0];results=[]
for family in FAMILIES:
 for seed in range(a.seed,a.seed+a.episodes):
  env=DetourEnv(family);obs,_=env.reset(seed=seed);agent=PlannedAgent(model);length=0.;start=time.monotonic()
  for _ in range(env.max_steps):
   before=env.pos.copy();action=agent.act(obs,env.pos,env.goal,env.dense_rays,env.dense_ranges)
   obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before)
   if term or trunc:break
  row=dict(family=family,seed=seed,seconds=time.monotonic()-start,path_length=float(length),replans=agent.planner.replans,map_updates=agent.planner.map_updates,**info)
  results.append(row);print(json.dumps(row),flush=True)
  Path(a.out).write_text(json.dumps(results,indent=2))
