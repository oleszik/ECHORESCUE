"""V15 CPU development/release evaluation with exact-identity resumption."""
import argparse,json,hashlib,fcntl,time
from pathlib import Path
import numpy as np,torch
from stable_baselines3 import PPO
from echorescue_nav.mission_env import make_env,PROFILES
from echorescue_nav.evasive_audit import audit
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--profile',choices=list(PROFILES),required=True);p.add_argument('--seed',type=int,required=True);p.add_argument('--count',type=int);p.add_argument('--families',nargs='+');p.add_argument('--out',required=True);a=p.parse_args();torch.set_num_threads(1)
if a.seed>=24000000000:
 from echorescue_nav.mission_audit import verify_frozen
 frozen=verify_frozen()
else:frozen=json.loads(Path('experiments/evasive_v14/frozen.json').read_text())
model=PPO.load(frozen['model'],device='cpu');families=a.families or list(PROFILES[a.profile][1]);count=a.count or PROFILES[a.profile][2];out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True);lock=out.with_suffix('.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
identity=dict(profile=a.profile,seed=a.seed,count=count,families=families,model_sha256=frozen['model_sha256'],sources={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in Path('echorescue_nav').glob('mission*.py')},evaluator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest());rows=[]
if out.exists():
 d=json.loads(out.read_text());assert d['identity']==identity;rows=d['rows']
done={(r['family'],r['seed']) for r in rows}
for family in families:
 for seed in range(a.seed,a.seed+count):
  if (family,seed) in done:continue
  env=make_env(a.profile,family);obs,_=env.reset(seed=seed)
  from echorescue_nav.outage_safety import RecoveryAgent
  agent=RecoveryAgent(model);trace=[];start=time.monotonic()
  for _ in range(env.max_steps):
   age=env.sensor_age;stamp=env.frame.stamp;valid=valid_frame(env.frame);ea=env.echo_age;ev=valid_frame(env.echo_frame);es=env.echo_frame.stamp
   action=agent.act(obs,env.estimated_pos,env.control_goal if hasattr(env,'control_goal') else env.goal,env.frame,age)
   if a.profile=='static':action=action*.5
   obs,_,term,trunc,info=env.step(action);mode=env.shield.emergency_mode if env.shield.emergency_mode!='normal' else env.shield.backup_mode
   trace.append(dict(control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_stamp=es,echo_valid=bool(ev),mode=mode,safe_command=env.shield.last_command.tolist(),position=env.pos.tolist(),goal_distance=info['distance']))
   if term or trunc:break
  rows.append(dict(seed=seed,profile=a.profile,seconds=time.monotonic()-start,contract_audit=audit(trace),trace=trace,**info));atomic_json(out,dict(identity=identity,rows=rows));print(a.profile,family,seed,info['success'],info['collision'],info['steps'],flush=True);env.close()
