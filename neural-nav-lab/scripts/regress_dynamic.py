"""Previously qualified static layout families under the new controller."""
import time,json
from pathlib import Path
import torch
from stable_baselines3 import PPO
from echorescue_nav.robust_env import RobustEnv
from echorescue_nav.generalization import FAMILIES
from echorescue_nav.dynamic_sensing import DynamicAgent,DynamicShield
from echorescue_nav.training import atomic_json
import argparse
p=argparse.ArgumentParser();p.add_argument('--profile',choices=['legacy','gap','recovery','measured'],default='legacy');p.add_argument('--seed',type=int,default=3000002000);p.add_argument('--selection',default='runs/dynamic_v6/selection.json');p.add_argument('--out',default='runs/dynamic_v6/static_regression.json');args=p.parse_args()
if args.profile in ['gap','recovery','measured']:
 from echorescue_nav.dynamic_gap_tracking import GapAwareAgent as DynamicAgent,GapAwareShield as DynamicShield
if args.profile=='recovery':
 from echorescue_nav.dynamic_recovery import RecoveryAgent as DynamicAgent
if args.profile=='measured':
 from echorescue_nav.dynamic_measured import MeasuredAgent as DynamicAgent
root=Path('runs/dynamic_v6')
while not (Path(args.selection)).exists():time.sleep(5)
model=PPO.load(json.loads((Path(args.selection)).read_text())['selected']['model'],device='cpu');torch.set_num_threads(1);rows=[]
for f in FAMILIES:
 for seed in range(args.seed,args.seed+20):
  e=RobustEnv(f);obs,_=e.reset(seed=seed);e.shield=DynamicShield(e);a=DynamicAgent(model)
  for _ in range(e.max_steps):
   action=a.act(obs,e.estimated_pos,e.goal,e.frame,e.sensor_age)*.5;obs,_,t,tr,info=e.step(action)
   if t or tr:break
  rows.append(dict(seed=seed,**info));atomic_json(args.out,dict(profile=args.profile,rows=rows));e.close()
 print(f,sum(x['success'] for x in rows if x['family']==f),flush=True)
