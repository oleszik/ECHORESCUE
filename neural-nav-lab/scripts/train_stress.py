"""Local V7 PPO fine tuning; atomic optimizer checkpoints and curriculum resume."""
import argparse,time,json,hashlib
from pathlib import Path
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3.common.monitor import Monitor
from echorescue_nav.stress_env import StressEnv
from echorescue_nav.stress_scenes import FAMILIES
from echorescue_nav.training import recover,Checkpoints,atomic_json
p=argparse.ArgumentParser();p.add_argument('--seed',type=int,required=True);p.add_argument('--steps',type=int,default=32768);a=p.parse_args();torch.set_num_threads(2)
run=Path(f'runs/stress_v7/seed{a.seed}');run.mkdir(parents=True,exist_ok=True)
base=Path('models/planner_ppo_v6_measured/model.zip');config=dict(version='v7',seed=a.seed,base_steps=294912,new_steps=a.steps,base_sha256=hashlib.sha256(base.read_bytes()).hexdigest(),source={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/stress_scenes.py','echorescue_nav/stress_env.py']},curriculum='2048 worker steps stop/start,2048 occlusion,2048 combined,then random mix; full V6 sensing faults throughout',families=list(FAMILIES))
if (run/'config.json').exists() and json.loads((run/'config.json').read_text())!=config:raise ValueError('Training configuration changed; use a fresh run')
env=DummyVecEnv([lambda i=i:Monitor(StressEnv('auto',planned=True),str(run/f'episodes_{i}_{time.time_ns()}.csv'),info_keywords=('success','collision','family')) for i in range(4)])
model,meta=recover(run,env);resumed=model is not None
if meta is not None and meta.get('config')!=config:raise ValueError('Checkpoint configuration does not match this run')
if model is None:model=PPO.load(base,device='cpu',env=env);model.set_random_seed(a.seed)
for i,worker in enumerate(env.envs):worker.unwrapped.training_steps=max(0,(model.num_timesteps-294912)//4);worker.reset(seed=700000+a.seed*10000+i)
model.tensorboard_log=str(run/'tensorboard');atomic_json(run/'config.json',config);remaining=max(0,294912+a.steps-model.num_timesteps);start=time.monotonic()
if remaining:model.learn(total_timesteps=remaining,reset_num_timesteps=False,callback=Checkpoints(run,config,8192),tb_log_name='PPO')
if remaining or not (run/'training.json').exists():atomic_json(run/'training.json',dict(steps=model.num_timesteps,seconds=time.monotonic()-start,config=config))
atomic_json(run/'last_resume.json',dict(resumed=resumed,remaining_before=remaining,steps=model.num_timesteps));env.close();print(a.seed,model.num_timesteps,flush=True)
