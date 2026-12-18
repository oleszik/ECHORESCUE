"""Reproduce the V11 retained failure as development, logging measured tracks."""
import argparse,json,subprocess,time
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.conflict_native import ConflictNativeEnv,generate_conflict_world
from echorescue_nav.outage_safety import RecoveryAgent
from echorescue_nav.training import atomic_json
def main():
 p=argparse.ArgumentParser();p.add_argument('--root',default='runs/return_v12/diagnosis');a=p.parse_args();root=Path(a.root);root.mkdir(parents=True,exist_ok=True);world=root/'world.sdf';generate_conflict_world(world,'crossing_loss',18110000004)
 server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=(root/'server.log').open('w'),stderr=subprocess.STDOUT);env=None
 try:
  torch.set_num_threads(1);model=PPO.load('models/planner_ppo_v10/model.zip',device='cpu');time.sleep(2);env=ConflictNativeEnv(world.with_suffix('.json'),backup=True);obs,_=env.reset(seed=18110000004);agent=RecoveryAgent(model);rows=[]
  for _ in range(1200):
   f=env.frame;tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),count=q.count,stamp=q.stamp,static=bool(env.shield.tracker.is_static(q))) for q in env.shield.tracker.tracks]
   action=agent.act(obs,env.estimated_pos,env.goal,f,env.sensor_age);obs,_,t,tr,info=env.step(action)
   rows.append(dict(time=env.dynamic_time,position=env.pos.tolist(),actor=env.mover_positions[0].tolist(),age=env.sensor_age,frame_stamp=f.stamp,tracks=tracks,gate=env.shield.gate.mode,last_clearance=env.shield.last_clearance,command=env.shield.last_command.tolist(),**info))
   if t or tr:break
  atomic_json(root/'result.json',dict(rows=rows,**info));print(json.dumps(info))
 finally:
  if env is not None:env.close()
  server.terminate();server.wait(timeout=10)

if __name__=='__main__':main()
