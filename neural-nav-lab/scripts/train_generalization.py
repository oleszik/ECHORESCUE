import argparse,time,json
from pathlib import Path
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3.common.monitor import Monitor
from echorescue_nav.generalization import GeneralizationEnv,FAMILIES
from echorescue_nav.training import recover,Checkpoints,atomic_json
p=argparse.ArgumentParser();p.add_argument('--seed',type=int,required=True);p.add_argument('--steps',type=int,default=65536);a=p.parse_args()
torch.set_num_threads(2);run=Path(f'runs/generalization_v4/seed{a.seed}');run.mkdir(parents=True,exist_ok=True)
env=DummyVecEnv([lambda i=i:Monitor(GeneralizationEnv(planned=True),str(run/f'episodes_{i}_{time.time_ns()}.csv'),info_keywords=('success','collision','family')) for i in range(4)])
config=dict(version='v4',seed=a.seed,base_steps=131072,phase_steps=a.steps,families=list(FAMILIES),uncertainty=dict(range_noise_std_m=.025,ray_dropout=.04),scope='world-frame CPU; native yaw fixed')
if (run/'config.json').exists() and json.loads((run/'config.json').read_text())!=config:raise ValueError('Run configuration mismatch')
model,meta=recover(run,env)
if model is None:
 model=PPO.load('models/planner_ppo_v3/model.zip',device='cpu',env=env);model.set_random_seed(a.seed)
for i,worker in enumerate(env.envs):
 worker.unwrapped.training_steps=max(0,(model.num_timesteps-131072)//4)
 worker.reset(seed=a.seed*10000+i)
model.tensorboard_log=str(run/'tensorboard');atomic_json(run/'config.json',config)
remaining=max(0,131072+a.steps-model.num_timesteps);start=time.monotonic()
if remaining:model.learn(total_timesteps=remaining,reset_num_timesteps=False,callback=Checkpoints(run,config,8192),tb_log_name='PPO')
if remaining or not (run/'training.json').exists():atomic_json(run/'training.json',dict(steps=model.num_timesteps,seconds=time.monotonic()-start,config=config))
env.close()
print('Completed',a.seed,model.num_timesteps,flush=True)
