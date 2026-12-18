import argparse,json,time,hashlib
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.dynamic_env import DynamicEnv as RobustEnv
from echorescue_nav.dynamic_sensing import DynamicAgent as RobustAgent
from echorescue_nav.dynamic_scenes import FAMILIES
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--profile',choices=['legacy','gap','recovery','measured'],default='legacy');p.add_argument('--model',default='models/planner_ppo_v5/model.zip');p.add_argument('--count',type=int,default=10);p.add_argument('--seed',type=int,default=2700000000);p.add_argument('--stage',type=int,default=3);p.add_argument('--families',nargs='+',default=list(FAMILIES));p.add_argument('--old-stack',action='store_true');p.add_argument('--out',required=True);a=p.parse_args();torch.set_num_threads(1)
if a.profile in ['gap','recovery']:
 from echorescue_nav.dynamic_gap_env import GapDynamicEnv as RobustEnv
 from echorescue_nav.dynamic_gap_tracking import GapAwareAgent as RobustAgent
if a.profile=='recovery':
 from echorescue_nav.dynamic_recovery import RecoveryAgent as RobustAgent
if a.profile=='measured':
 from echorescue_nav.dynamic_measured import MeasuredEnv as RobustEnv,MeasuredAgent as RobustAgent
if a.stage!=3:raise ValueError('V6 evaluation uses the full V5 fault contract; stage ablations are not supported')
verify_candidate(a.model)
model=PPO.load(a.model,device='cpu');out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True)
identity=dict(model_sha256=hashlib.sha256(Path(a.model).read_bytes()).hexdigest(),count=a.count,seed=a.seed,stage=a.stage,families=a.families,old_stack=a.old_stack)
if a.profile!='legacy':identity['profile']=a.profile
rows=[]
if out.exists():
 d=json.loads(out.read_text());assert d['identity']==identity,'Resume identity mismatch';rows=d['rows']
done={(x['family'],x['seed']) for x in rows}
for family in a.families:
 for seed in range(a.seed,a.seed+a.count):
  if (family,seed) in done:continue
  env=RobustEnv(family,stage=a.stage);obs,_=env.reset(seed=seed);agent=RobustAgent(model)
  if a.old_stack:
   from echorescue_nav.robust_sensing import RobustAgent as OldAgent,RobustShield
   agent=OldAgent(model);env.shield=RobustShield(env)
  start=time.monotonic();max_age=0.;max_error=0.;length=0.
  for _ in range(env.max_steps):
   before=env.pos.copy();max_age=max(max_age,env.sensor_age);max_error=max(max_error,np.linalg.norm(env.pos-env.estimated_pos))
   action=agent.act(obs,env.estimated_pos,env.goal,env.frame,env.sensor_age);obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before);max_age=max(max_age,env.sensor_age);max_error=max(max_error,info['pose_error'])
   if term or trunc:break
  rows.append(dict(policy_switches=getattr(agent,'policy_switches',0),cleared_voxels=getattr(agent.planner,'cleared',0),replans=agent.planner.replans,map_updates=agent.planner.map_updates,seed=seed,max_sensor_age=float(max_age),max_pose_error=float(max_error),path_length=float(length),seconds=time.monotonic()-start,**info))
  atomic_json(out,dict(identity=identity,rows=rows))
 g=[x for x in rows if x['family']==family];print(family,len(g),sum(x['success'] for x in g),sum(x['collision'] for x in g),flush=True)
