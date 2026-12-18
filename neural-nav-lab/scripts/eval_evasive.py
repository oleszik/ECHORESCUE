"""V11 paired modality experiment; full traces, resumable identity checks."""
import argparse,hashlib,json,time,fcntl
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.evasive_env import EvasiveEnv as ConflictEnv
from echorescue_nav.conflict_env import ConflictEnv as LegacyEnv
from echorescue_nav.evasive_audit import audit,verify_frozen
from echorescue_nav.conflict_scenes import FAMILIES
from echorescue_nav.outage_safety import RecoveryAgent
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--seed',type=int,required=True);p.add_argument('--count',type=int,default=3);p.add_argument('--out',required=True);p.add_argument('--families',nargs='+',default=list(FAMILIES),choices=FAMILIES);a=p.parse_args();torch.set_num_threads(1)
modelpath=Path('models/planner_ppo_v10/model.zip');verify_candidate(modelpath);model=PPO.load(modelpath,device='cpu');out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True);lock=out.with_suffix('.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
identity=dict(evaluator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),seed=a.seed,count=a.count,families=a.families,model_sha256=hashlib.sha256(modelpath.read_bytes()).hexdigest(),source={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(list(Path('echorescue_nav').glob('conflict*.py'))+list(Path('echorescue_nav').glob('return*.py'))+list(Path('echorescue_nav').glob('escape*.py'))+list(Path('echorescue_nav').glob('evasive*.py')))})
if a.seed>=21100000000:
 from echorescue_nav.evasive_audit import verify_frozen as verify_return
 verify_return()
rows=[]
if out.exists():
 d=json.loads(out.read_text());assert d['identity']==identity;rows=d['rows']
done={(x['family'],x['seed'],x['backup']) for x in rows}
for family in a.families:
 for seed in range(a.seed,a.seed+a.count):
  for backup in [True]:
   if (family,seed,backup) in done:continue
   e=(ConflictEnv if backup else LegacyEnv)(family,True);obs,_=e.reset(seed=seed);agent=RecoveryAgent(model);trace=[];start=time.monotonic();drop_distance=None;fault_start=e.scene.outages[0][0]
   for _ in range(e.max_steps):
    lidar_stamp=e.frame.stamp;lidar_valid=valid_frame(e.frame);age=e.sensor_age;frame=e.echo_frame;ea=e.echo_age;pos=e.pos.copy();vel=e.velocity.copy();now=e.steps*e.dt;actor=e.scene.movers[0].position(now)
    if drop_distance is None and now>=fault_start:drop_distance=float(np.linalg.norm(actor-pos))
    action=agent.act(obs,e.estimated_pos,e.goal,e.frame,age);obs,_,t,tr,info=e.step(action)
    trace.append(dict(return_interventions=getattr(e.shield,'return_interventions',0),return_best_effort=getattr(e.shield,'return_best_effort',0),control_frame_stamp=lidar_stamp,control_frame_valid=bool(lidar_valid),time=e.steps*e.dt,position=e.pos.tolist(),actor=e.scene.movers[0].position(e.steps*e.dt).tolist(),velocity=vel.tolist(),lidar_age=age,echo_age=ea,echo_stamp=frame.stamp,echo_valid=bool(valid_frame(frame)),echo_ranges=frame.ranges.tolist(),safe_command=e.shield.last_command.tolist(),mode=getattr(e.shield,'emergency_mode','normal') if getattr(e.shield,'emergency_mode','normal')!='normal' else info['backup_mode']))
    if t or tr:break
   contract=audit(trace,True)
   row=dict(seed=seed,controller='v14' if backup else 'v11',backup=backup,seconds=time.monotonic()-start,outages=e.scene.outages,drop_actor_distance_m=drop_distance,trace_audit_passed=contract['passed'],contract_audit=contract,trace=trace,**info);rows.append(row);atomic_json(out,dict(identity=identity,rows=rows));print(family,seed,backup,info['success'],info['collision'],info['steps'],round(info['min_dynamic_clearance'],3),flush=True);e.close()
