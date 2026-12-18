"""Guarded runtime for the V10 outage recovery qualification."""
import argparse,json
from pathlib import Path
import torch
from stable_baselines3 import PPO
from .robust_artifacts import verify_candidate
from .outage_env import OutageEnv
from .outage_scenes import FAMILIES
from .outage_safety import RecoveryAgent as MeasuredAgent
from .training import atomic_json

def load_outage(root=None):
    root=Path(root) if root else Path(__file__).resolve().parents[1]/'models/planner_ppo_v10'
    if not (root/'candidate.json').exists():raise ValueError('V10 has not passed qualification')
    card=json.loads((root/'candidate.json').read_text())
    if card['status']!='passed_cpu_and_native_outage_gates':raise ValueError('V10 has not passed qualification')
    verify_candidate(root/'model.zip');torch.set_num_threads(2)
    return PPO.load(root/'model.zip',device='cpu'),dict(card,name='PPO V10 outage recovery')

def main():
    p=argparse.ArgumentParser();p.add_argument('--family',choices=FAMILIES,default='hidden_turn_outage');p.add_argument('--seed',type=int,default=16040000000);p.add_argument('--out',default='results/v10_rollout.json');a=p.parse_args()
    model,card=load_outage();env=OutageEnv(a.family);obs,_=env.reset(seed=a.seed);agent=MeasuredAgent(model)
    for _ in range(env.max_steps):
        action=agent.act(obs,env.estimated_pos,env.control_goal,env.frame,env.sensor_age);obs,_,t,tr,info=env.step(action)
        if t or tr:break
    out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True);atomic_json(out,dict(model=card['name'],seed=a.seed,path=[p.tolist() for p in env.path],**info));print(json.dumps(info))
if __name__=='__main__':main()
