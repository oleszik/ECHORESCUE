import torch,argparse,json
from pathlib import Path
from stable_baselines3 import PPO
from echorescue_nav.dynamic_env import DynamicEnv
from echorescue_nav.dynamic_gap_tracking import GapAwareShield
from echorescue_nav.dynamic_policy_progress_development import PolicyProgressRecoveryAgent as GapAwareAgent
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--seed',type=int,default=2990000000);p.add_argument('--count',type=int,default=25);p.add_argument('--out',required=True);a=p.parse_args();torch.set_num_threads(1);m=PPO.load('runs/dynamic_v6/seed2/checkpoint_000000294912.zip',device='cpu');rows=[]
for seed in range(a.seed,a.seed+a.count):
 e=DynamicEnv('doorway');o,_=e.reset(seed=seed);e.shield=GapAwareShield(e);agent=GapAwareAgent(m)
 for _ in range(1200):
  c=agent.act(o,e.estimated_pos,e.goal,e.frame,e.sensor_age);o,_,t,tr,info=e.step(c)
  if t or tr:break
 rows.append(dict(seed=seed,policy_switches=agent.policy_switches,**info));atomic_json(a.out,rows);print(seed,info['success'],info['collision'],info['steps'],info['min_dynamic_clearance'],flush=True)
