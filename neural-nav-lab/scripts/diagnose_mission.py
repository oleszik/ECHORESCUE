"""Paired retained-failure development; controller sees only measured sensors."""
import argparse,json,time,hashlib
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.dynamic_measured import MeasuredEnv
from echorescue_nav.outage_safety import RecoveryAgent
from echorescue_nav.evasive_safety import EvasiveShield
from echorescue_nav.mission_safety import MissionShield
from echorescue_nav.conflict_sensing import EchoSensor
from echorescue_nav.evasive_audit import audit
from echorescue_nav.geometry import directions
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--variant',choices=['v14','v15'],default='v15');p.add_argument('--out',required=True);p.add_argument('--count',type=int);a=p.parse_args();torch.set_num_threads(1);model=PPO.load('models/planner_ppo_v10/model.zip',device='cpu')
class EchoEnv(MeasuredEnv):
 def __init__(self,family):self.echo_sensor=None;self.echo_frame=None;self.echo_age=np.inf;super().__init__(family)
 def _observe(self):
  obs=super()._observe()
  if self.echo_sensor is not None:
   t=self.steps*self.dt;self.echo_frame=self.echo_sensor.measure(t,self.pos,self.estimated_pos,self.rotation,self.boxes);self.echo_age=t-self.echo_frame.stamp
  return obs
cases=json.loads(Path('experiments/v14_expanded/verdict.json').read_text())['cpu_failures'];cases=cases[:a.count] if a.count else cases;rows=[];out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True)
for c in cases:
 e=EchoEnv(c['family']);e.body_rays=np.vstack((directions(64,13),[[0,0,1],[0,0,-1]]));e.reset(seed=c['seed']);e.echo_sensor=EchoSensor(c['seed']);obs=e._observe();e.shield=(MissionShield if a.variant=='v15' else EvasiveShield)(e);agent=RecoveryAgent(model);trace=[];start=time.monotonic()
 for _ in range(e.max_steps):
  age=e.sensor_age;stamp=e.frame.stamp;valid=valid_frame(e.frame);ea=e.echo_age;ev=valid_frame(e.echo_frame);action=agent.act(obs,e.estimated_pos,e.goal,e.frame,age);obs,_,term,trunc,info=e.step(action);mode=e.shield.emergency_mode if e.shield.emergency_mode!='normal' else e.shield.backup_mode
  trace.append(dict(control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_valid=bool(ev),mode=mode,safe_command=e.shield.last_command.tolist(),position=e.pos.tolist(),requested_action=action.tolist(),goal_distance=info['distance']))
  if term or trunc:break
 rows.append(dict(variant=a.variant,seed=c['seed'],trace=trace,audit=audit(trace),seconds=time.monotonic()-start,**info));atomic_json(out,dict(scope='Retained V14 failures used for development, not cold qualification',source_sha256=hashlib.sha256(Path('echorescue_nav/mission_safety.py').read_bytes()).hexdigest(),rows=rows));print(c['family'],c['seed'],info['success'],info['collision'],info['steps'],round(info['distance'],3),flush=True);e.close()
