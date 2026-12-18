"""All-heading behavior-cloning warm start followed by actual PPO updates."""
import argparse,json,time
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3.common.monitor import Monitor
from echorescue_nav.detour_scenes import LocalWaypointEnv
from echorescue_nav.training import Checkpoints,atomic_json,recover

p=argparse.ArgumentParser();p.add_argument('--run',default='runs/detour_v3/local_seed0');p.add_argument('--steps',type=int,default=65536);a=p.parse_args()
run=Path(a.run);run.mkdir(parents=True,exist_ok=True);torch.set_num_threads(2)
env=DummyVecEnv([lambda:Monitor(LocalWaypointEnv()) for _ in range(4)])
config=dict(version='waypoint-v3',seed=0,training='sensor-state PD demonstrations then PPO',backend='cpu-local-waypoint',observation_version=1,sensors='lidar',safety=True)
if (run/'config.json').exists() and json.loads((run/'config.json').read_text())!=config:raise ValueError('Run configuration mismatch')
atomic_json(run/'config.json',config)
model,meta=recover(run,env)
resumed=model is not None
if not resumed:
 model=PPO('MlpPolicy',env,seed=0,device='cpu',n_steps=256,batch_size=128,n_epochs=5,
           learning_rate=1e-4,target_kl=.025,policy_kwargs=dict(net_arch=[64,64],log_std_init=-1.5),tensorboard_log=str(run/'tensorboard'),verbose=0)
if not resumed:
 # Demonstrations depend only on local goal and velocity. No obstacle-map labels.
 rng=np.random.default_rng(0);count=30000
 obs=rng.uniform(0,1,(count,129)).astype(np.float32)
 obs[:,:3]=rng.uniform(-.5,.5,(count,3));obs[:,3:6]=rng.uniform(-.6,.6,(count,3));obs[:,6:9]=rng.normal(0,.02,(count,3));obs[:,57:]=0
 # Include near-waypoint states to train precise tracking instead of stopping short.
 obs[:count//2,:3]=rng.uniform(-.15,.15,(count//2,3))
 y=np.clip(1.2*obs[:,:3]*10-.4*obs[:,3:6]*2,-1,1).astype(np.float32)
 x=torch.from_numpy(obs);y=torch.from_numpy(y)
 started=time.monotonic();optimizer=torch.optim.Adam(model.policy.parameters(),lr=8e-4)
 for epoch in range(30):
  for batch in rng.permutation(count).reshape(-1,500):
   predicted=model.policy.get_distribution(x[batch]).distribution.mean
   loss=torch.nn.functional.mse_loss(predicted,y[batch]);optimizer.zero_grad();loss.backward();optimizer.step()
  if epoch%5==0:print('BC',epoch,float(loss.detach()),flush=True)
 model.save(run/'bc_warmstart.zip')
 atomic_json(run/'bc_warmstart.json',dict(config=config,steps=0))
 print('BC seconds',time.monotonic()-started,flush=True)
else:
 for worker in env.envs:worker.unwrapped.training_steps=model.num_timesteps//4
started=time.monotonic()
remaining=max(0,a.steps-model.num_timesteps)
model.tensorboard_log=str(run/'tensorboard')
if remaining:
 model.learn(total_timesteps=remaining,reset_num_timesteps=False,callback=Checkpoints(run,config,interval=8192),tb_log_name='PPO')
if remaining or not (run/'training.json').exists():
 atomic_json(run/'training.json',dict(steps=model.num_timesteps,seconds=time.monotonic()-started,resumed=resumed,config=config))
print('Completed',model.num_timesteps,'steps in',time.monotonic()-started,flush=True)
env.close()
