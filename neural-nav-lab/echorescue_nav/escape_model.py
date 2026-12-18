"""Opt-in V13 research runtime, gated by its initial frozen CPU/native results."""
import argparse,json
from pathlib import Path
import torch
from stable_baselines3 import PPO
from .escape_audit import verify_frozen
from .escape_env import EscapeEnv
from .conflict_scenes import FAMILIES
from .outage_safety import RecoveryAgent
from .training import atomic_json

def load_escape():
    card=verify_frozen();p=Path('experiments/escape_v13/verdict.json')
    if not p.exists():raise ValueError('V13 has not completed its initial gate')
    verdict=json.loads(p.read_text())
    if verdict['status']!='passed_initial_escape_gate' or not verdict['gates']['v13']:raise ValueError('V13 failed its initial gate; keep V10 as default')
    torch.set_num_threads(1);return PPO.load(card['model'],device='cpu'),dict(verdict,name='V13 measured-track recovery · retained PPO')

def main():
    p=argparse.ArgumentParser();p.add_argument('--family',choices=FAMILIES,default='crossing_loss');p.add_argument('--seed',type=int,default=20040000000);p.add_argument('--out',default='results/v13_rollout.json');a=p.parse_args();model,card=load_escape();env=EscapeEnv(a.family,True);obs,_=env.reset(seed=a.seed);agent=RecoveryAgent(model)
    for _ in range(env.max_steps):
        action=agent.act(obs,env.estimated_pos,env.goal,env.frame,env.sensor_age);obs,_,t,tr,info=env.step(action)
        if t or tr:break
    atomic_json(a.out,dict(model=card['name'],seed=a.seed,path=[p.tolist() for p in env.path],**info));print(json.dumps(info));env.close()
if __name__=='__main__':main()
