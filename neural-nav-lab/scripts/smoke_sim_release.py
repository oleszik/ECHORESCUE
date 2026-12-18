"""Explicit candidate check from the installed copy; never changes the default."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.mission_audit import verify_frozen,audit
from echorescue_nav.mission_env import make_env
from echorescue_nav.outage_safety import RecoveryAgent
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.qualified_model import selected_card
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--out',required=True);a=p.parse_args();root=Path(__file__).resolve().parents[1];b=root/'models/simulation_release_1';card=json.loads((b/'candidate.json').read_text());assert card['status'] in ['pending_simulation_release_install','passed_simulation_release_gates'];verify_frozen();verify_candidate(b/'model.zip')
for n,h in card['evidence_sha256'].items():assert hashlib.sha256((b/n).read_bytes()).hexdigest()==h,n
default_before=selected_card()[0].name;torch.set_num_threads(1);model=PPO.load(b/'model.zip',device='cpu');rows=[]
for profile,family in [('v6','doorway'),('near','crossing_loss')]:
 env=make_env(profile,family);obs,_=env.reset(seed=23040000000);agent=RecoveryAgent(model);trace=[]
 for _ in range(env.max_steps):
  age=env.sensor_age;stamp=env.frame.stamp;valid=valid_frame(env.frame);ea=env.echo_age;ev=valid_frame(env.echo_frame);action=agent.act(obs,env.estimated_pos,env.goal,env.frame,age);obs,_,term,trunc,info=env.step(action);mode=env.shield.emergency_mode if env.shield.emergency_mode!='normal' else env.shield.backup_mode
  trace.append(dict(control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_valid=bool(ev),mode=mode,safe_command=env.shield.last_command.tolist()))
  if term or trunc:break
 contract=audit(trace);assert info['success'] and not info['collision'] and contract['passed'];rows.append(dict(info,profile=profile,family=family,contract_audit=contract));env.close()
out=dict(passed=True,root=str(root),model_sha256=card['model_sha256'],default_before=default_before,default_after=selected_card()[0].name,rows=rows);atomic_json(a.out,out);print(json.dumps(out))
