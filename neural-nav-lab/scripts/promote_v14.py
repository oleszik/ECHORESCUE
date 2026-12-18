"""Promote only after the separately frozen expanded V14 gates pass."""
import json,hashlib,shutil
from pathlib import Path
from echorescue_nav.evasive_audit import verify_frozen
from echorescue_nav.qualified_model import selected_card
from echorescue_nav.training import atomic_json
root=Path.cwd();frozen=verify_frozen();evidence=root/'experiments/v14_expanded';v=json.loads((evidence/'verdict.json').read_text())
assert v['status']=='passed_expanded_v14_gates' and v['cpu_gate'] and v['native_gate'] and v['cpu_episodes']==470 and v['native_episodes']==60 and v['audit_passes']==530 and v['cpu_collisions']==v['native_collisions']==0
protocol=json.loads((evidence/'protocol.json').read_text());assert protocol['controller_source_sha256']==frozen['source_sha256']
for n,h in protocol['harness_sha256'].items():assert hashlib.sha256((root/n).read_bytes()).hexdigest()==h,n
checks=json.loads((evidence/'evidence_sha256.json').read_text())
for n,h in checks.items():assert hashlib.sha256((evidence/n).read_bytes()).hexdigest()==h,n
b=root/'models/planner_ppo_v14'
if b.exists() and any(b.iterdir()):raise RuntimeError('V14 model directory already contains artifacts; preserve it and inspect before promotion')
b.mkdir(parents=True,exist_ok=True);shutil.copy2(root/frozen['model'],b/'model.zip');sources=dict(frozen['source_sha256']);sources['echorescue_nav/qualified_model.py']=hashlib.sha256((root/'echorescue_nav/qualified_model.py').read_bytes()).hexdigest()
for n in sources:
 p=b/'source_snapshot'/n;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/n,p)
for p in evidence.iterdir():
 if p.is_file():q=b/'evidence'/p.name;q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
card=dict(status='passed_cpu_and_native_expanded_evasive_gates',runtime='evasive_v14',model_sha256=frozen['model_sha256'],source_sha256=sources,evidence_sha256={str(p.relative_to(b)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (b/'evidence').iterdir()},qualification=v,policy_training='Retained V10 PPO weights; no new training',scope='Bounded single-drone V14 encounter families; 470 earlier-family CPU routes, 60 expanded native flights')
atomic_json(b/'candidate.json',card);selected_card(root,model_dir='models/planner_ppo_v14');atomic_json(root/'models/qualified_default.json',dict(model_dir='models/planner_ppo_v14',runtime='evasive_v14',scope=card['scope']));print('Promoted qualified lab default to V14; original application defaults unchanged')
