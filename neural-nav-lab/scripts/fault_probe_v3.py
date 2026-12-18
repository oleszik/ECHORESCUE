"""Closed-loop CPU sensor fault development pilot; faults affect actual control inputs."""
import json
from pathlib import Path
import numpy as np
from stable_baselines3 import PPO
from echorescue_nav.mapping import PlannedAgent
from echorescue_nav.detour_scenes import DetourEnv,FAMILIES
model=PPO.load('models/planner_ppo_v3/model.zip',device='cpu');rows=[]
for fault in ('half_second_lidar_outage','twenty_percent_dropout'):
 for family in FAMILIES:
  for seed in (7000,7001):
   env=DetourEnv(family);obs,_=env.reset(seed=seed);agent=PlannedAgent(model);rng=np.random.default_rng(seed);stop_checks=[]
   for step in range(env.max_steps):
    age=0.
    if fault=='half_second_lidar_outage' and 30<=step<35:
     env.dense_ranges[:]=np.nan;obs[9:57]=0;age=.5
    elif fault=='twenty_percent_dropout':
     env.dense_ranges[rng.random(len(env.dense_ranges))<.2]=10
     obs[9:57][rng.random(48)<.2]=1
    action=agent.act(obs,env.pos,env.goal,env.dense_rays,env.dense_ranges,age=age)
    if age:stop_checks.append(bool(np.all(action==0)))
    obs,_,term,trunc,info=env.step(action)
    if term or trunc:break
   row=dict(fault=fault,family=family,seed=seed,stop_checks=stop_checks,**info)
   rows.append(row);print(json.dumps(row),flush=True)
   Path('runs/detour_v3/fault_pilot.json').write_text(json.dumps(rows,indent=2))
