"""V10 CPU evaluation; transport and measured recovery audits, no oracle control."""
import argparse,json,time,hashlib,fcntl
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.outage_env import OutageEnv
from echorescue_nav.outage_scenes import FAMILIES
from echorescue_nav.outage_safety import RecoveryAgent
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.outage_audit import audit_trace
from echorescue_nav.dynamic_measured import MeasuredAgent
from echorescue_nav.dynamic_gap_tracking import GapAwareShield
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--model',default='models/planner_ppo_v9/model.zip');p.add_argument('--controller',choices=['recovery','legacy'],default='recovery');p.add_argument('--count',type=int,default=5);p.add_argument('--seed',type=int,default=16010000000);p.add_argument('--families',nargs='+',choices=FAMILIES,default=list(FAMILIES));p.add_argument('--out',required=True);a=p.parse_args();torch.set_num_threads(1);verify_candidate(a.model);model=PPO.load(a.model,device='cpu');out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True);lock=out.with_suffix('.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
identity=dict(model_sha256=hashlib.sha256(Path(a.model).read_bytes()).hexdigest(),controller=a.controller,seed=a.seed,count=a.count,families=a.families,source={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/outage_scenes.py','echorescue_nav/outage_env.py','echorescue_nav/outage_safety.py']})
rows=[]
if out.exists():
 d=json.loads(out.read_text());assert d['identity']==identity;rows=d['rows']
done={(x['family'],x['seed']) for x in rows}
for f in a.families:
 for seed in range(a.seed,a.seed+a.count):
  if (f,seed) in done:continue
  e=OutageEnv(f);obs,_=e.reset(seed=seed);agent=RecoveryAgent(model) if a.controller=='recovery' else MeasuredAgent(model)
  if a.controller=='legacy':e.shield=GapAwareShield(e)
  trace=[];start=time.monotonic();length=0.;max_age=0.
  for _ in range(e.max_steps):
   before=e.pos.copy();age=e.sensor_age;control_stamp=e.frame.stamp;control_valid=valid_frame(e.frame);action=agent.act(obs,e.estimated_pos,e.goal,e.frame,age);obs,_,t,tr,info=e.step(action);length+=np.linalg.norm(e.pos-before);max_age=max(max_age,age,e.sensor_age)
   trace.append(dict(simulation_time=e.steps*e.dt,control_sensor_age=age,control_frame_stamp=control_stamp,control_frame_valid=bool(control_valid),frame_stamp=e.frame.stamp,safe_command=e.shield.last_command.tolist(),position=e.pos.tolist(),actor_position=e.scene.movers[0].position(e.steps*e.dt).tolist(),actor_velocity=e.scene.movers[0].velocity(e.steps*e.dt).tolist(),mode=info['recovery_mode']))
   if t or tr:break
  rows.append(dict(recovery_trace_audit=audit_trace(trace),seed=seed,model_steps=model.num_timesteps,seconds=time.monotonic()-start,path_length=float(length),max_sensor_age=max_age,trace=trace,**info));atomic_json(out,dict(identity=identity,rows=rows));e.close()
 print(f,sum(x['success'] for x in rows if x['family']==f),sum(x['collision'] for x in rows if x['family']==f),flush=True)
