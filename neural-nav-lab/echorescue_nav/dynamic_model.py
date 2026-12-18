"""Checksum-verified, qualified v6 CPU runtime."""
import argparse,hashlib,json
from pathlib import Path
import torch
from stable_baselines3 import PPO
from .dynamic_scenes import FAMILIES
from .dynamic_measured import MeasuredEnv as RobustEnv
from .dynamic_measured import MeasuredAgent as RobustAgent
from .mapping import PlannedAgent
from .training import atomic_json

def load_dynamic(root=None):
    base=Path(__file__).resolve().parents[1];root=Path(root) if root else base/'models/planner_ppo_v6_measured'
    if not (root/'candidate.json').exists():raise ValueError('V6 measured-route candidate has not been qualified')
    card=json.loads((root/'candidate.json').read_text())
    if card['status']!='passed_cpu_and_native_dynamic_gates':raise ValueError('V6 has not passed both qualification gates')
    if hashlib.sha256((root/'model.zip').read_bytes()).hexdigest()!=card['model_sha256']:raise ValueError('Model checksum mismatch')
    for name,expected in card['source_sha256'].items():
        if hashlib.sha256((base/name).read_bytes()).hexdigest()!=expected:raise ValueError('Source checksum mismatch: '+name)
    torch.set_num_threads(2)
    return PPO.load(root/'model.zip',device='cpu'),dict(card,name='planner-assisted PPO v6 measured-route / predictive safety')

def main():
    p=argparse.ArgumentParser();p.add_argument('--family',choices=FAMILIES,default='crossing');p.add_argument('--seed',type=int,default=5200000000);p.add_argument('--image');p.add_argument('--out',default='results/v6_rollout.json');a=p.parse_args()
    model,card=load_dynamic();env=RobustEnv(a.family);obs,_=env.reset(seed=a.seed);agent=RobustAgent(model)
    for _ in range(env.max_steps):
        action=agent.act(obs,env.estimated_pos,env.goal,env.frame,env.sensor_age);obs,_,term,trunc,info=env.step(action)
        if term or trunc:break
    if a.image:
        from .visualize import frame
        frame(env,a.image)
    out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True);atomic_json(out,dict(model=card['name'],seed=a.seed,path=[x.tolist() for x in env.path],**info));print(json.dumps(info))

if __name__=='__main__':main()
