"""Report every fixed protocol-2 case; do not move acceptance thresholds."""
import json,hashlib,shutil,os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import numpy as np
from echorescue_nav.mission_audit import verify_frozen,audit
from echorescue_nav.training import atomic_json
from torch.utils.tensorboard import SummaryWriter
b=Path('experiments/search_return_2');p=b/'protocol.json';protocol=json.loads(p.read_text());protocol_sha=hashlib.sha256(p.read_bytes()).hexdigest();verify_frozen()
for n,h in protocol['source_sha256'].items():assert hashlib.sha256(Path(n).read_bytes()).hexdigest()==h,n
g=protocol['gates'];groups=[];rows=[];e=b/'evidence';e.mkdir(exist_ok=True)
for backend in ['cpu','native']:
 for c in protocol[backend]:
  root=Path(f"runs/search_return/final2_{backend}_{c['family']}");identity=json.loads((root/'mission-identity.json').read_text());a=json.loads((root/'mission-results.json').read_text())
  assert all(identity[k]==v for k,v in dict(c,backend=backend).items());assert identity['protocol_sha256']==protocol_sha and identity['model_sha256']==protocol['model_sha256'];assert identity['executive_sha256']==protocol['source_sha256']['echorescue_nav/search_return.py'] and identity['runner_sha256']==protocol['source_sha256']['scripts/search_return_mission.py']
  assert len(a)==c['count']*2 and {(r['seed'],r['beacon_present']) for r in a}=={(seed,presence) for seed in range(c['seed'],c['seed']+c['count']) for presence in [True,False]}
  for r in a:
   assert [t['step'] for t in r['control_trace']]==list(range(1,r['steps']+1));contract=audit(r['control_trace']);assert r['contract_audit']==contract
   recalculated=bool(r['phase']=='complete' and not r['aborted'] and r['search_completed'] and r['beacon_found']==r['beacon_present'] and r['returned'] and r['settled'] and not r['collision'] and contract['passed'] and r['home_error_m']<=protocol['plan']['max_home_error'] and r['hold_drift_m']<=protocol['plan']['max_hold_drift'] and r['hold_final_speed_m_s']<=protocol['plan']['max_hold_speed'] and r['reset_count']==1)
   assert recalculated==r['passed'];r['evaluation_backend']=backend;rows.append(r)
  x=dict(backend=backend,profile=c['profile'],family=c['family'],missions=len(a),passed=sum(r['passed'] for r in a),correct_search=sum(r['correct_search_result'] for r in a),returned=sum(r['returned'] for r in a),settled=sum(r['settled'] for r in a),collisions=sum(r['collision'] for r in a),audits=sum(r['contract_audit']['passed'] for r in a),max_home_error_m=max(r['home_error_m'] for r in a),max_hold_drift_m=max(r['hold_drift_m'] for r in a),max_hold_final_speed_m_s=max(r['hold_final_speed_m_s'] for r in a),min_body_clearance_m=min(r['min_body_clearance_m'] for r in a),max_actor_path_error_m=max(r['max_actor_path_error_m'] for r in a),mean_simulation_seconds=float(np.mean([r['simulation_seconds'] for r in a])))
  x['gate']=x['passed']/x['missions']>=g['family_success'] and x['collisions']==0 and x['audits']==x['missions'] and all(r['reset_count']==1 for r in a)
  if backend=='native':x['gate']=x['gate'] and x['min_body_clearance_m']>=g['min_native_clearance_m'] and x['max_actor_path_error_m']<=g['max_native_actor_error_m']
  groups.append(x)
  for name in ['mission-results.json','mission-identity.json']:shutil.copy2(root/name,e/f"{backend}_{c['family']}_{name}")
assert len(rows)==32
passed=all(x['gate'] for x in groups) and all(sum(x['passed'] for x in groups if x['backend']==backend)/sum(x['missions'] for x in groups if x['backend']==backend)>=g['backend_success'] for backend in ['cpu','native'])
failures=[{k:r[k] for k in ['evaluation_backend','profile','family','seed','beacon_present','phase','collision','search_completed','correct_search_result','returned','settled','home_error_m','hold_drift_m','hold_final_speed_m_s']} for r in rows if not r['passed']]
v=dict(status='passed_assigned_zone_mission_gates' if passed else 'failed_assigned_zone_mission_gates',groups=groups,missions=32,passed=sum(r['passed'] for r in rows),collisions=sum(r['collision'] for r in rows),audits=sum(r['contract_audit']['passed'] for r in rows),failures=failures,model_sha256=protocol['model_sha256'],protocol_sha256=protocol_sha,scope='Assigned-zone synthetic beacon search and return; one drone; not human detection')
atomic_json(b/'verdict.json',v);atomic_json(e/'verdict.json',v)
for src,dst in [('/tmp/search-return-all-tests-v2.txt','navigation-tests.txt'),('/tmp/search-return-application-tests.txt','application-tests.txt')]:
 if Path(src).exists():shutil.copy2(src,e/dst)
atomic_json(e/'sha256.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in e.iterdir() if p.is_file() and p.name!='sha256.json'})
w=SummaryWriter('runs/search_return/qualification')
for x in groups:
 name=x['backend']+'/'+x['family'];w.add_scalar(name+'/mission_success',x['passed']/x['missions'],0);w.add_scalar(name+'/collisions',x['collisions'],0);w.add_scalar(name+'/max_home_error_m',x['max_home_error_m'],0)
w.close()
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,ax=plt.subplots(figsize=(10,4));ax.bar([x['backend']+' / '+x['family'] for x in groups],[x['passed']/x['missions'] for x in groups],color=['#198974' if x['gate'] else '#b85050' for x in groups]);ax.set_ylim(0,1.2);ax.set_ylabel('Complete mission fraction');ax.tick_params(axis='x',rotation=15)
for i,x in enumerate(groups):ax.text(i,x['passed']/x['missions']+.03,f"{x['passed']}/{x['missions']}\n{x['collisions']} collisions",ha='center',fontsize=9)
fig.tight_layout();fig.savefig('results/search-return-evaluation.png',dpi=140);plt.close(fig)
lines=['# Assigned-zone search and return — actual evaluation','',f"Verdict: **{v['status']}**. The immutable navigation controller and PPO weights are unchanged.",'','| Backend | Scene | Complete missions | Correct search | Returned | Settled | Collisions | Audits |','|---|---|---:|---:|---:|---:|---:|---:|']
for x in groups:lines.append(f"| {x['backend']} | {x['family']} | {x['passed']}/{x['missions']} | {x['correct_search']} | {x['returned']} | {x['settled']} | {x['collisions']} | {x['audits']} |")
lines+=['','24 CPU missions use 12 unique scene configurations with positive/negative pairs; 8 native missions use 4 distinct configurations with positive/negative pairs. Pairs are not independent scene draws. Native timing/trajectories can differ. All accepted results are retained without retries.','',f"Maximum true-home error: {max(r['home_error_m'] for r in rows):.3f} m. Maximum hold drift: {max(r['hold_drift_m'] for r in rows):.3f} m. Maximum final hold speed: {max(r['hold_final_speed_m_s'] for r in rows):.3f} m/s. Every trace is checked for monotonic step continuity and one observed reset.",'','## Mission behavior and development history','','The executive uses measured position for leg arrival and records measured home once. Outbound travel, search, return, braking and continuous hold share one plant, map and sensor clock. The synthetic distress sensor has bounded range/visibility and reception noise. Three distinct fresh packets confirm the signal; an absent beacon is recorded as not found. Beacon packets do not steer the drone.','', 'Early development caught premature hold measurement and safety-driven motion during hold. The executive now waits for an uninterrupted stable hold within a fixed deadline. One candidate/cohort was withdrawn after review found it consumed evaluator arrival; all partial data and source are retained under protocol 1. Protocol 2 uses fresh seeds and measured arrival. No qualification result from protocol 1 is counted.','']
if failures:
 lines+=['## Failed cases','']+[f"- {r['evaluation_backend']} {r['family']} seed {r['seed']} beacon={r['beacon_present']}: phase={r['phase']}, collision={r['collision']}, returned={r['returned']}, settled={r['settled']}." for r in failures]
lines+=['','## Scope and stopping point','','This is a bounded assigned-zone synthetic-beacon workflow, not autonomous building coverage, human recognition, realistic acoustic propagation, battery/reserve qualification, ArduPilot guidance or aircraft validation. See [fixed protocol](SEARCH_RETURN_PROTOCOL_2.md) and `experiments/search_return_2/evidence` for every result and identity.','',('The declared mission gates passed. Use this frozen bounded workflow; further model training is not required for this scope.' if passed else 'The mission extension failed its declared gate and remains unqualified. Preserve the qualified one-way navigation default; the exact failures above are the next blockers. Do not tune this cohort to manufacture acceptance.'),'','![Actual mission evaluation](results/search-return-evaluation.png)','']
Path('SEARCH_RETURN_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(v,indent=2))
