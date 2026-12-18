"""Prepare a non-default bundle only after all cold simulation gates pass."""
import json,hashlib,shutil
from pathlib import Path
from echorescue_nav.mission_audit import verify_frozen
from echorescue_nav.training import atomic_json
root=Path.cwd();f=verify_frozen();e=root/'experiments/simulation_release_1';v=json.loads((e/'verdict.json').read_text());assert v['status']=='passed_simulation_release_gates' and v['cpu_gate'] and v['native_gate'] and v['cpu_episodes']==560 and v['native_episodes']==80 and v['audit_passes']==640 and v['cpu_collisions']==v['native_collisions']==0
for name in ['resume-check.json','native-resume-check.json']:
 assert json.loads((e/name).read_text())['passed'],name
for n,h in json.loads((e/'evidence_sha256.json').read_text()).items():assert hashlib.sha256((e/n).read_bytes()).hexdigest()==h,n
b=root/'models/simulation_release_1'
if b.exists() and any(b.iterdir()):raise RuntimeError('Preserve existing release artifacts; inspect before replacing')
b.mkdir(parents=True,exist_ok=True);shutil.copy2(root/f['model'],b/'model.zip')
for n in f['source_sha256']:
 p=b/'source_snapshot'/n;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/n,p)
for p in e.iterdir():
 if p.is_file():q=b/'evidence'/p.name;q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
card=dict(status='pending_simulation_release_install',runtime='mission_v15',release='EchoRescue Navigation Lab Simulation Release 1.0',model_sha256=f['model_sha256'],source_sha256=f['source_sha256'],evidence_sha256={str(p.relative_to(b)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (b/'evidence').iterdir()},qualification=v,policy_training='Retained PPO weights; progress-aware safety candidate selection',scope='Single-drone bounded simulator; see RELEASE_TARGET.md')
atomic_json(b/'candidate.json',card);print('Prepared pending bundle. Qualified default is unchanged until installed-copy checks pass.')
