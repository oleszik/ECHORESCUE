"""Opt-in V14 research runtime, gated by its initial frozen CPU/native results."""
import argparse,json
from pathlib import Path
import torch
from stable_baselines3 import PPO
from .evasive_audit import verify_frozen
from .evasive_env import EvasiveEnv
from .conflict_scenes import FAMILIES
from .outage_safety import RecoveryAgent
from .training import atomic_json

def load_evasive():
    card=verify_frozen();p=Path('experiments/evasive_v14/verdict.json')
    if not p.exists():raise ValueError('V14 has not completed its initial gate')
    verdict=json.loads(p.read_text())
    if verdict['status']!='passed_initial_evasive_gate' or not verdict['gates']['v14']:raise ValueError('V14 failed its initial gate; keep V10 as default')
    torch.set_num_threads(1);return PPO.load(card['model'],device='cpu'),dict(verdict,name='V14 fresh-sensor emergency recovery · retained PPO')

def main():
    p=argparse.ArgumentParser();p.add_argument('--family',choices=FAMILIES,default='crossing_loss');p.add_argument('--seed',type=int,default=21040000000);p.add_argument('--out',default='results/v14_rollout.json');a=p.parse_args();model,card=load_evasive();env=EvasiveEnv(a.family,True);obs,_=env.reset(seed=a.seed);agent=RecoveryAgent(model)
    for _ in range(env.max_steps):
        action=agent.act(obs,env.estimated_pos,env.goal,env.frame,env.sensor_age);obs,_,t,tr,info=env.step(action)
        if t or tr:break
    atomic_json(a.out,dict(model=card['name'],seed=a.seed,path=[p.tolist() for p in env.path],**info));print(json.dumps(info));env.close()
if __name__=='__main__':main()
