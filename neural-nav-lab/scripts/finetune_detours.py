import json,time
from pathlib import Path
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3.common.monitor import Monitor
from echorescue_nav.detour_scenes import PlannedDetourTrainingEnv
from echorescue_nav.training import recover,Checkpoints,atomic_json

run=Path('runs/detour_v3/planned_finetune');run.mkdir(exist_ok=True)
torch.set_num_threads(2)
env=DummyVecEnv([lambda i=i:Monitor(PlannedDetourTrainingEnv(),str(run/f'episodes_{i}_{time.time_ns()}.csv'),info_keywords=('success','collision','family')) for i in range(4)])
config=dict(version='planner-assisted-v3',seed=0,sensors='lidar',backend='cpu-sensor-planned-detour',start_steps=65536,phase_steps=65536,curriculum=['blocks','barrier','doorway','u_trap'],stage_steps_per_worker=4096)
atomic_json(run/'config.json',config)
model,meta=recover(run,env)
if model is None:
 model,_=recover('runs/detour_v3/local_seed0')
 model.set_env(env)
else:
 for worker in env.envs:worker.unwrapped.training_steps=(model.num_timesteps-65536)//4
model.tensorboard_log=str(run/'tensorboard')
start=time.monotonic();remaining=max(0,131072-model.num_timesteps)
if remaining:model.learn(total_timesteps=remaining,reset_num_timesteps=False,callback=Checkpoints(run,config,8192),tb_log_name='PPO')
if remaining or not (run/'training.json').exists():
 atomic_json(run/'training.json',dict(steps=model.num_timesteps,seconds=time.monotonic()-start,config=config))
print('Finished detour PPO:',model.num_timesteps,'steps',time.monotonic()-start,'seconds',flush=True)
env.close()
