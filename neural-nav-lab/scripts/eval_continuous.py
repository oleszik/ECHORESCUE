"""V7 independent CPU evaluation with scenario and control identity checks."""
import argparse,json,time,hashlib
from pathlib import Path
import torch,numpy as np
from stable_baselines3 import PPO
from echorescue_nav.continuous_env import ContinuousEnv as StressEnv
from echorescue_nav.continuous_scenes import FAMILIES
from echorescue_nav.dynamic_measured import MeasuredAgent
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
from echorescue_nav.continuous_evidence import ContinuousEvidence as ReacquisitionAudit
p=argparse.ArgumentParser();p.add_argument('--model',default='models/planner_ppo_v8/model.zip');p.add_argument('--count',type=int,default=10);p.add_argument('--seed',type=int,default=14010000000);p.add_argument('--families',nargs='+',choices=FAMILIES,default=list(FAMILIES));p.add_argument('--out',required=True);a=p.parse_args();torch.set_num_threads(1)
verify_candidate(a.model);model=PPO.load(a.model,device='cpu');out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True)
import fcntl
lock=out.with_suffix(out.suffix+'.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
identity=dict(model_sha256=hashlib.sha256(Path(a.model).read_bytes()).hexdigest(),seed=a.seed,count=a.count,families=a.families,source={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/continuous_scenes.py','echorescue_nav/continuous_env.py']})
rows=[]
if out.exists():
 d=json.loads(out.read_text());assert d['identity']==identity,'Resume identity mismatch';rows=d['rows']
done={(x['family'],x['seed']) for x in rows}
for family in a.families:
 for seed in range(a.seed,a.seed+a.count):
  if (family,seed) in done:continue
  env=StressEnv(family);obs,_=env.reset(seed=seed);agent=MeasuredAgent(model);reacquisition=ReacquisitionAudit();start=time.monotonic();max_age=0.;max_error=0.;length=0.;gap_start=None;gap_records=[]
  for _ in range(env.max_steps):
   before_hidden=env.audit.base.hidden_since;before=env.pos.copy();max_age=max(max_age,env.sensor_age);max_error=max(max_error,np.linalg.norm(env.pos-env.estimated_pos))
   action=agent.act(obs,env.estimated_pos,env.control_goal,env.frame,env.sensor_age);obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before);max_age=max(max_age,env.sensor_age);max_error=max(max_error,info['pose_error'])
   hidden=env.audit.base.hidden_since
   if before_hidden is None and hidden is not None:gap_start=(hidden,env.pos.copy())
   if gap_start is not None and before_hidden is not None and hidden is None:
    gap_records.append(dict(duration_s=env.steps*env.dt-gap_start[0],drone_displacement_m=float(np.linalg.norm(env.pos-gap_start[1]))));gap_start=None
   reacquisition.update(env,info,env.steps*env.dt,env.scene.movers[0].position(env.steps*env.dt));info.update(reacquisition.serial())
   if term or trunc:break
  rows.append(dict(gap_records=gap_records,seed=seed,seconds=time.monotonic()-start,path_length=float(length),max_sensor_age=float(max_age),max_pose_error=float(max_error),cleared_voxels=agent.planner.cleared,**info));atomic_json(out,dict(identity=identity,rows=rows));env.close()
 print(family,sum(x['family']==family for x in rows),sum(x['success'] for x in rows if x['family']==family),sum(x['collision'] for x in rows if x['family']==family),flush=True)
