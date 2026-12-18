"""Load the frozen, evaluated CPU navigation stack, including its sensor shield."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from .selected_search import DenseSafetyEnv


def load_selected(root=None):
    root=Path(root) if root else Path(__file__).resolve().parents[1]/'models/selected_cpu_ppo'
    card=json.loads((root/'model.json').read_text())
    if hashlib.sha256((root/'model.zip').read_bytes()).hexdigest()!=card['policy_sha256']:
        raise ValueError('Selected model checksum mismatch')
    if hashlib.sha256(Path(__file__).with_name('selected_search.py').read_bytes()).hexdigest()!=card['shield_source_sha256']:
        raise ValueError('Selected safety source checksum mismatch')
    torch.set_num_threads(2)
    return PPO.load(root/'model.zip',device='cpu'),card


def main():
    p=argparse.ArgumentParser(description='Run the qualified CPU-simulator PPO + dense-LiDAR safety stack')
    p.add_argument('--difficulty',type=int,choices=range(4),default=2)
    p.add_argument('--episodes',type=int,default=10)
    p.add_argument('--seed',type=int,default=60000)
    p.add_argument('--out',default='results/selected_rollouts.json')
    p.add_argument('--image')
    a=p.parse_args()
    model,card=load_selected()
    env=DenseSafetyEnv(sensors='lidar',difficulty=a.difficulty,clearance=card['safety_clearance_m'])
    rows=[]
    for i in range(a.episodes):
        obs,_=env.reset(seed=a.seed+i)
        for _ in range(env.max_steps):
            action,_=model.predict(obs,deterministic=True)
            obs,_,term,trunc,info=env.step(action)
            if term or trunc:break
        rows.append(dict(seed=a.seed+i,**info))
    if a.image:
        from .visualize import frame
        frame(env,a.image)
    result=dict(model=card['name'],difficulty=a.difficulty,episodes=a.episodes,
                success_rate=float(np.mean([r['success'] for r in rows])),
                collision_rate=float(np.mean([r['collision'] for r in rows])),rows=rows)
    path=Path(a.out);path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))


if __name__=='__main__':main()
