"""V10 weights/recovery and dense LiDAR on preserved earlier CPU scenario families."""
import argparse,json,time,hashlib
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.geometry import directions
from echorescue_nav.dynamic_measured import MeasuredEnv
from echorescue_nav.outage_safety import RecoveryAgent as MeasuredAgent
from echorescue_nav.escape_safety import EscapeShield as GapAwareShield
from echorescue_nav.escape_audit import verify_frozen
from echorescue_nav.continuous_env import ContinuousEnv
from echorescue_nav.continuous_scenes import FAMILIES as CONTINUOUS
from echorescue_nav.robust_env import RobustEnv
from echorescue_nav.stress_env import StressEnv
from echorescue_nav.reveal_env import RevealEnv
from echorescue_nav.generalization import FAMILIES as STATIC
from echorescue_nav.dynamic_scenes import FAMILIES as DYNAMIC
from echorescue_nav.stress_scenes import FAMILIES as STRESS
from echorescue_nav.reveal_scenes import FAMILIES as REVEAL
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--profile',choices=['static','v6','v7','v8','v9'],required=True);p.add_argument('--model',required=True);p.add_argument('--seed',type=int,required=True);p.add_argument('--out',required=True);a=p.parse_args();frozen=verify_frozen();torch.set_num_threads(1);verify_candidate(a.model);model=PPO.load(a.model,device='cpu')
E,fs,count={'static':(RobustEnv,STATIC,20),'v6':(MeasuredEnv,DYNAMIC,25),'v7':(StressEnv,STRESS,30),'v8':(RevealEnv,REVEAL,30),'v9':(ContinuousEnv,CONTINUOUS,30)}[a.profile]
import fcntl
rows=[];out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True);lock=out.with_suffix(out.suffix+'.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
identity=dict(profile=a.profile,seed=a.seed,model_sha256=hashlib.sha256(Path(a.model).read_bytes()).hexdigest(),source_sha256=frozen['source_sha256'],evaluator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),resolution=[64,13]);
if out.exists():
 d=json.loads(out.read_text());assert d['identity']==identity;rows=d['rows']
done={(x['family'],x['seed']) for x in rows}
for f in fs:
 for seed in range(a.seed,a.seed+count):
  if (f,seed) in done:continue
  e=E(f);e.body_rays=np.vstack((directions(64,13),[[0,0,1],[0,0,-1]]));obs,_=e.reset(seed=seed);e.shield=GapAwareShield(e);agent=MeasuredAgent(model)
  for _ in range(e.max_steps):
   action=agent.act(obs,e.estimated_pos,e.control_goal if hasattr(e,'control_goal') else e.goal,e.frame,e.sensor_age)
   if a.profile=='static':action=action*.5
   obs,_,term,trunc,info=e.step(action)
   if term or trunc:break
  rows.append(dict(seed=seed,**info));atomic_json(out,dict(identity=identity,rows=rows));e.close()
 print(f,len([x for x in rows if x['family']==f]),sum(x['success'] for x in rows if x['family']==f),flush=True)
