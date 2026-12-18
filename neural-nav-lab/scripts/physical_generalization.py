"""Fresh native-physics trials, sensor-built maps, no evaluator route inputs."""
import argparse,json,subprocess,time,hashlib
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.mapping import PlannedAgent
from echorescue_nav.generalization import FAMILIES
from echorescue_nav.generalization_gazebo import generate_generalization as generate_detour,sensor_frame
from echorescue_nav.generalization_native import NoisyPhysicalEnv as PhysicalPredictiveEnv
from echorescue_nav.training import recover,atomic_json
from echorescue_nav.geometry import swept_collision


def main():
 p=argparse.ArgumentParser();p.add_argument('--run',default='runs/detour_v3/planned_finetune');p.add_argument('--model')
 p.add_argument('--resume',action='store_true');p.add_argument('--root',required=True);p.add_argument('--seed',type=int,default=5000);p.add_argument('--count',type=int,default=1)
 p.add_argument('--families',nargs='+',choices=FAMILIES,default=list(FAMILIES))
 a=p.parse_args();root=Path(a.root);root.mkdir(parents=True,exist_ok=True)
 import fcntl,os
 _lock=(root/'worker.lock').open('w');fcntl.flock(_lock,fcntl.LOCK_EX)
 _lock.write(str(os.getpid()));_lock.flush()
 if (root/'results.json').exists() and not a.resume:raise ValueError('Use a fresh directory or explicit --resume')
 torch.set_num_threads(2)
 if a.model:model=PPO.load(a.model,device='cpu')
 else:model,_=recover(a.run)
 identity=dict(seed=a.seed,count=a.count,families=a.families,model_sha256=hashlib.sha256(Path(a.model).read_bytes()).hexdigest() if a.model else 'latest:'+a.run)
 if (root/'identity.json').exists() and json.loads((root/'identity.json').read_text())!=identity:raise ValueError('Resume configuration mismatch')
 atomic_json(root/'identity.json',identity)
 rows=json.loads((root/'results.json').read_text()) if (root/'results.json').exists() else []
 done={(r['family'],r['seed']) for r in rows}
 for family in a.families:
  for seed in range(a.seed,a.seed+a.count):
   if (family,seed) in done:continue
   world=root/f'{family}_{seed}.sdf';generate_detour(world,family,seed)
   with world.with_suffix('.log').open('w') as log:
    server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
   env=None
   try:
    time.sleep(2);env=PhysicalPredictiveEnv(world.with_suffix('.json'));env.max_steps=1000
    obs,_=env.reset(seed=seed);agent=PlannedAgent(model);trace=[];length=0.;start=time.monotonic();latencies=[]
    for _ in range(env.max_steps):
     before=env.pos.copy();rotation,offset,age=sensor_frame(env);t=time.monotonic()
     action=agent.act(obs,env.pos,env.goal,env.dense_rays,env.dense_ranges,rotation,offset,age)
     latencies.append(time.monotonic()-t)
     obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before)
     trace.append(dict(position=env.pos.tolist(),goal_distance=info['distance'],sensor_age=age))
     if term or trunc:break
    hover={}
    if info['success']:
     hold_start=env.pos.copy();env.publisher.publish(env.Twist());env._advance(500);env._sync()
     hover=dict(displacement_m=float(np.linalg.norm(env.pos-hold_start)),speed_m_s=float(np.linalg.norm(env.velocity)),goal_distance_m=float(np.linalg.norm(env.goal-env.pos)),collision=bool(env.contacts or swept_collision(hold_start,env.pos,env.boxes,.22)))
    row=dict(hover=hover,family=family,seed=seed,model_steps=model.num_timesteps,path_length=float(length),replans=agent.planner.replans,map_updates=agent.planner.map_updates,seconds=time.monotonic()-start,mean_control_ms=float(np.mean(latencies)*1000),p95_control_ms=float(np.percentile(latencies,95)*1000),trace=trace,**info)
    rows.append(row);print(json.dumps({k:v for k,v in row.items() if k!='trace'}),flush=True)
   finally:
    if env is not None:env.close()
    server.terminate()
    try:server.wait(timeout=8)
    except subprocess.TimeoutExpired:server.kill();server.wait()
   atomic_json(root/'results.json',rows)
 print('Physical detour evaluation complete',flush=True)


if __name__=='__main__':main()
