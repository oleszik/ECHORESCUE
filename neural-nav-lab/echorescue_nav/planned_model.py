"""Frozen planner-assisted PPO stack: checked artifacts and a runnable CPU CLI."""
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from .mapping import PlannedAgent
from .detour_scenes import DetourEnv,FAMILIES


def load_planned(root=None):
    base=Path(__file__).resolve().parents[1]
    root=Path(root) if root else base/'models/planner_ppo_v3'
    card=json.loads((root/'model.json').read_text())
    if hashlib.sha256((root/'model.zip').read_bytes()).hexdigest()!=card['policy_sha256']:
        raise ValueError('Planner PPO model checksum mismatch')
    for name,expected in card['source_sha256'].items():
        if hashlib.sha256((base/'echorescue_nav'/name).read_bytes()).hexdigest()!=expected:
            raise ValueError('Planner stack source checksum mismatch: '+name)
    torch.set_num_threads(2)
    return PPO.load(root/'model.zip',device='cpu'),card


def main():
    p=argparse.ArgumentParser(description='Run the sensor-map/A*/PPO detour navigator')
    p.add_argument('--family',choices=FAMILIES,default='u_trap');p.add_argument('--seed',type=int,default=3200000000)
    p.add_argument('--episodes',type=int,default=5);p.add_argument('--out',default='results/planner_v3_rollouts.json')
    p.add_argument('--image');a=p.parse_args()
    model,card=load_planned();rows=[]
    for i in range(a.episodes):
        env=DetourEnv(a.family);obs,_=env.reset(seed=a.seed+i);agent=PlannedAgent(model);length=0.
        for _ in range(env.max_steps):
            before=env.pos.copy();action=agent.act(obs,env.pos,env.goal,env.dense_rays,env.dense_ranges)
            obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before)
            if term or trunc:break
        rows.append(dict(seed=a.seed+i,replans=agent.planner.replans,path_length=float(length),**info))
    if a.image:
        from .visualize import frame
        frame(env,a.image)
    result=dict(model=card['name'],family=a.family,episodes=a.episodes,goals=sum(r['success'] for r in rows),collisions=sum(r['collision'] for r in rows),rows=rows)
    path=Path(a.out);path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))


if __name__=='__main__':main()
