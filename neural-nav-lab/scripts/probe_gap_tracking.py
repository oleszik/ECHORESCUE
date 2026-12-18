"""Development regression of the observed native failure; not final holdout."""
import json,time,subprocess
from pathlib import Path
import torch
from stable_baselines3 import PPO
from echorescue_nav.dynamic_native import DynamicNativeEnv,generate_dynamic_world
from echorescue_nav.dynamic_gap_tracking import GapAwareShield,GapAwareAgent
from echorescue_nav.training import atomic_json

def main():
 import argparse
 p=argparse.ArgumentParser();p.add_argument('--seed',type=int,default=6100000014);p.add_argument('--name',default='gap_envelope_dev');a=p.parse_args()
 root=Path('runs/dynamic_v6')/a.name;root.mkdir(parents=True,exist_ok=True);world=root/'doorway.sdf';generate_dynamic_world(world,'doorway',a.seed)
 with world.with_suffix('.log').open('w') as log:server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
 env=None
 try:
  time.sleep(2);torch.set_num_threads(2);env=DynamicNativeEnv(world.with_suffix('.json'));obs,_=env.reset(seed=a.seed);env.shield=GapAwareShield(env);agent=GapAwareAgent(PPO.load('runs/dynamic_v6/seed0/checkpoint_000000294912.zip',device='cpu'))
  for _ in range(env.max_steps):
   a=agent.act(obs,env.estimated_pos,env.goal,env.frame,env.sensor_age);obs,_,t,tr,info=env.step(a)
   if t or tr:break
  atomic_json(root/'result.json',info);print(info,flush=True)
 finally:
  if env:env.close()
  server.terminate()
  try:server.wait(timeout=8)
  except subprocess.TimeoutExpired:server.kill();server.wait()
if __name__=='__main__':main()
