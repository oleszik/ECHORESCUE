import argparse,time,json,hashlib
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.generalization import GeneralizationEnv,FAMILIES
from echorescue_nav.mapping import PlannedAgent
from echorescue_nav.training import atomic_json,recover
p=argparse.ArgumentParser();p.add_argument('--model');p.add_argument('--run');p.add_argument('--count',type=int,default=10);p.add_argument('--seed',type=int,default=2200000000);p.add_argument('--out',required=True);p.add_argument('--resume',action='store_true');p.add_argument('--families',nargs='+',choices=FAMILIES,default=list(FAMILIES));a=p.parse_args();torch.set_num_threads(1)
if a.model:model=PPO.load(a.model,device='cpu')
else:model,_=recover(a.run)
out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True)
identity=dict(model=a.model,run=a.run,steps=model.num_timesteps,seed=a.seed,count=a.count,families=a.families,model_sha=hashlib.sha256(Path(a.model).read_bytes()).hexdigest() if a.model else None)
rows=[]
if out.exists():
 if not a.resume:raise ValueError('Output exists; use --resume')
 old=json.loads(out.read_text())
 if old['identity']!=identity:raise ValueError('Resume mismatch')
 rows=old['rows']
done={(r['family'],r['seed']) for r in rows}
for family in a.families:
 for seed in range(a.seed,a.seed+a.count):
  if (family,seed) in done:continue
  env=GeneralizationEnv(family);obs,_=env.reset(seed=seed);agent=PlannedAgent(model);start=time.monotonic();length=0.
  for _ in range(env.max_steps):
   before=env.pos.copy();action=agent.act(obs,env.pos,env.goal,env.dense_rays,env.dense_ranges)
   obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before)
   if term or trunc:break
  rows.append(dict(seed=seed,path_length=float(length),seconds=time.monotonic()-start,**info));env.close()
  summary=[dict(family=f,episodes=len(g),goals=sum(x['success'] for x in g),collisions=sum(x['collision'] for x in g),mean_steps=float(np.mean([x['steps'] for x in g]))) for f in FAMILIES if (g:=[x for x in rows if x['family']==f])]
  atomic_json(out,dict(identity=identity,summary=summary,rows=rows))
 print(json.dumps(summary[-1]),flush=True)
