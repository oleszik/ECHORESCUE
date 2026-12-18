"""Evaluate frozen local-policy + sensor-map planning stacks on detour families."""
import argparse,json,time
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.mapping import PlannedAgent
from echorescue_nav.detour_scenes import DetourEnv,FAMILIES
from echorescue_nav.selected import load_selected
from echorescue_nav.training import recover,atomic_json
p=argparse.ArgumentParser();p.add_argument('--run',default='runs/detour_v3/local_seed0');p.add_argument('--model')
p.add_argument('--episodes',type=int,default=20);p.add_argument('--seed',type=int,default=2000)
p.add_argument('--no-planner',action='store_true');p.add_argument('--old',action='store_true');p.add_argument('--out',required=True)
p.add_argument('--trace',action='store_true');a=p.parse_args();torch.set_num_threads(2)
if a.old:model,meta=load_selected()
elif a.model:model=PPO.load(a.model,device='cpu');meta={}
else:model,meta=recover(a.run)
rows=[]
for family in FAMILIES:
 for seed in range(a.seed,a.seed+a.episodes):
  env=DetourEnv(family);obs,_=env.reset(seed=seed);agent=PlannedAgent(model);length=0.;trace=[];start=time.monotonic();latencies=[]
  for _ in range(env.max_steps):
   before=env.pos.copy();t=time.monotonic()
   if a.no_planner:action,_=model.predict(obs,deterministic=True)
   else:action=agent.act(obs,env.pos,env.goal,env.dense_rays,env.dense_ranges)
   latencies.append(time.monotonic()-t)
   obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before)
   if a.trace:trace.append(env.pos.tolist())
   if term or trunc:break
  row=dict(family=family,seed=seed,seconds=time.monotonic()-start,path_length=float(length),replans=agent.planner.replans,map_updates=agent.planner.map_updates,mean_control_ms=float(np.mean(latencies)*1000),**info)
  if a.trace:row['trace']=trace
  rows.append(row)
 summary=[]
 for f in FAMILIES:
  group=[r for r in rows if r['family']==f]
  if group:summary.append(dict(family=f,episodes=len(group),goals=sum(r['success'] for r in group),collisions=sum(r['collision'] for r in group),mean_steps=float(np.mean([r['steps'] for r in group])),mean_path=float(np.mean([r['path_length'] for r in group]))))
 atomic_json(a.out,dict(run=a.run,model=a.model,model_steps=model.num_timesteps,planner=not a.no_planner,scene_seed_start=a.seed,summary=summary,rows=rows))
 print(json.dumps(summary[-1]),flush=True)
