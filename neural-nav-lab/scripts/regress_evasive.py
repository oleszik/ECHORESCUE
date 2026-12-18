"""Frozen V14 compatibility gate: prior CPU worlds with independent acoustics."""
import argparse,json,time,hashlib,fcntl
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.geometry import directions
from echorescue_nav.dynamic_measured import MeasuredEnv
from echorescue_nav.outage_safety import RecoveryAgent
from echorescue_nav.evasive_safety import EvasiveShield
from echorescue_nav.evasive_audit import verify_frozen,audit
from echorescue_nav.conflict_sensing import EchoSensor
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.continuous_env import ContinuousEnv
from echorescue_nav.continuous_scenes import FAMILIES as CONTINUOUS
from echorescue_nav.robust_env import RobustEnv
from echorescue_nav.stress_env import StressEnv
from echorescue_nav.reveal_env import RevealEnv
from echorescue_nav.generalization import FAMILIES as STATIC
from echorescue_nav.dynamic_scenes import FAMILIES as DYNAMIC
from echorescue_nav.stress_scenes import FAMILIES as STRESS
from echorescue_nav.reveal_scenes import FAMILIES as REVEAL
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--profile',choices=['static','v6','v7','v8','v9'],required=True);p.add_argument('--seed',type=int,required=True);p.add_argument('--out',required=True);a=p.parse_args();frozen=verify_frozen();torch.set_num_threads(1);model=PPO.load(frozen['model'],device='cpu')
E,families,count={'static':(RobustEnv,STATIC,20),'v6':(MeasuredEnv,DYNAMIC,25),'v7':(StressEnv,STRESS,30),'v8':(RevealEnv,REVEAL,30),'v9':(ContinuousEnv,CONTINUOUS,30)}[a.profile]
class WithEcho(E):
 def __init__(self,family):self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf;super().__init__(family)
 def _observe(self):
  obs=super()._observe()
  if self.echo_sensor is not None:
   stamp=self.steps*self.dt;self.echo_frame=self.echo_sensor.measure(stamp,self.pos,self.estimated_pos,self.rotation,self.boxes);self.echo_age=stamp-self.echo_frame.stamp
  return obs
out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True);lock=out.with_suffix('.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
identity=dict(profile=a.profile,seed=a.seed,count=count,families=list(families),model_sha256=frozen['model_sha256'],source_sha256=frozen['source_sha256'],evaluator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),resolution=[64,13],acoustics='independent 24-cone V11 sensor')
rows=[]
if out.exists():
 d=json.loads(out.read_text());assert d['identity']==identity;rows=d['rows']
done={(r['family'],r['seed']) for r in rows}
for family in families:
 for seed in range(a.seed,a.seed+count):
  if (family,seed) in done:continue
  e=WithEcho(family);e.body_rays=np.vstack((directions(64,13),[[0,0,1],[0,0,-1]]));e.reset(seed=seed);e.echo_sensor=EchoSensor(seed);obs=e._observe();e.shield=EvasiveShield(e);agent=RecoveryAgent(model);trace=[];start=time.monotonic()
  for _ in range(e.max_steps):
   age=e.sensor_age;stamp=e.frame.stamp;valid=valid_frame(e.frame);ea=e.echo_age;ev=valid_frame(e.echo_frame);es=e.echo_frame.stamp
   action=agent.act(obs,e.estimated_pos,e.control_goal if hasattr(e,'control_goal') else e.goal,e.frame,age)
   if a.profile=='static':action*=.5
   obs,_,term,trunc,info=e.step(action);mode=e.shield.emergency_mode if e.shield.emergency_mode!='normal' else e.shield.backup_mode
   trace.append(dict(control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_stamp=es,echo_valid=bool(ev),mode=mode,safe_command=e.shield.last_command.tolist()))
   if term or trunc:break
  rows.append(dict(seed=seed,seconds=time.monotonic()-start,contract_audit=audit(trace),trace=trace,**info));atomic_json(out,dict(identity=identity,rows=rows));e.close()
 print(a.profile,family,len(rows),sum(r['success'] for r in rows),sum(r['collision'] for r in rows),flush=True)
