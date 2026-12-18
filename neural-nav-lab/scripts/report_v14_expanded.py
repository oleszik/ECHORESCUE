"""Expanded V14 evidence, exact cohort checks and strict promotion verdict."""
import os,json,hashlib,shutil,re
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.evasive_audit import verify_frozen,audit
from echorescue_nav.training import atomic_json
R=Path('runs/v14_expanded');B=Path('experiments/v14_expanded');frozen=verify_frozen();protocol=json.loads((B/'protocol.json').read_text())
assert protocol['controller_source_sha256']==frozen['source_sha256'] and protocol['model_sha256']==frozen['model_sha256']
for n,h in protocol['harness_sha256'].items():assert hashlib.sha256(Path(n).read_bytes()).hexdigest()==h,n
assert json.loads((B/'scenario_validation.json').read_text())['passed']
cpu=[];profiles=[];audit_rows=[];cpu_failures=[];cpu_families=[]
for name,(seed,expected) in protocol['cpu_profiles'].items():
 d=json.loads((R/f'{name}_regression.json').read_text());ident=d['identity'];rows=d['rows'];assert ident['seed']==seed and ident['source_sha256']==frozen['source_sha256'] and ident['model_sha256']==frozen['model_sha256'] and ident['evaluator_sha256']==protocol['harness_sha256']['scripts/regress_evasive.py']
 assert len(rows)==expected and {(r['family'],r['seed']) for r in rows}=={(f,s) for f in ident['families'] for s in range(seed,seed+ident['count'])}
 audits=[audit(r['trace']) for r in rows]
 for r,a in zip(rows,audits):
  audit_rows.append(dict(backend='cpu',profile=name,family=r['family'],seed=r['seed'],**a))
  if not r['success']:cpu_failures.append(dict(profile=name,family=r['family'],seed=r['seed'],collision=r['collision'],steps=r['steps'],distance_m=r['distance'],audit_passed=a['passed'],emergency_cycles=a['emergency_cycles']))
 x=dict(profile=name,episodes=len(rows),goals=sum(r['success'] for r in rows),collisions=sum(r['collision'] for r in rows),timeouts=sum(not r['success'] and not r['collision'] for r in rows),audits_passed=sum(a['passed'] for a in audits),mean_steps=float(np.mean([r['steps'] for r in rows])))
 for family in ident['families']:
  rr=[r for r in rows if r['family']==family];cpu_families.append(dict(profile=name,family=family,episodes=len(rr),goals=sum(r['success'] for r in rr),collisions=sum(r['collision'] for r in rr),timeouts=sum(not r['success'] and not r['collision'] for r in rr)))
 x['passed']=x['goals']/x['episodes']>=.95 and x['collisions']==0 and x['audits_passed']==len(rows);profiles.append(x);cpu+=rows
native=[];native_summary=[]
for family in ['head_on','crossing_loss','screened_approach']:
 root=R/f'native_{family}';ident=json.loads((root/'identity.json').read_text());rows=json.loads((root/'results.json').read_text());assert ident['seed']==22200000000 and ident['count']==20 and ident['families']==[family] and ident['model_sha256']==frozen['model_sha256'] and ident['evaluator_sha256']==protocol['harness_sha256']['scripts/physical_evasive.py']
 assert len(rows)==20 and {(r['family'],r['seed']) for r in rows}=={(family,s) for s in range(22200000000,22200000020)}
 audits=[audit(r['trace']) for r in rows]
 for r,a in zip(rows,audits):audit_rows.append(dict(backend='native',family=family,seed=r['seed'],**a))
 holds=[r['hover'] for r in rows if r['success']]
 x=dict(family=family,episodes=20,goals=sum(r['success'] for r in rows),collisions=sum(r['collision'] for r in rows),timeouts=sum(not r['success'] and not r['collision'] for r in rows),audits_passed=sum(a['passed'] for a in audits),min_body_clearance_m=min(r['min_dynamic_clearance'] for r in rows),max_actor_path_error_m=max(r['max_motion_error'] for r in rows),arrival_collisions=sum(h['collision'] for h in holds),max_arrival_drift_m=max((h['displacement_m'] for h in holds),default=0),max_arrival_speed_m_s=max((h['speed_m_s'] for h in holds),default=0),mean_simulation_time_s=float(np.mean([r['trace'][-1]['simulation_time'] for r in rows])))
 x['passed']=x['goals']/20>=.9 and x['collisions']==0 and x['audits_passed']==20 and x['min_body_clearance_m']>=.1 and x['max_actor_path_error_m']<=.15 and x['arrival_collisions']==0 and x['max_arrival_drift_m']<=.3 and x['max_arrival_speed_m_s']<=.2;native_summary.append(x);native+=rows
cpu_pass=all(x['passed'] for x in profiles);native_pass=all(x['passed'] for x in native_summary) and sum(r['success'] for r in native)/60>=.95
failures=[]
for r in native:
 if not r['success'] or r.get('hover',{}).get('collision',False):
  x=r['trace'][-1];failures.append(dict(family=r['family'],seed=r['seed'],collision=r['collision'],timeout=not r['success'] and not r['collision'],time_s=x['simulation_time'],mode=x['mode'],lidar_age_s=x['control_sensor_age'],audit_passed=audit(r['trace'])['passed']))
tests=(R/'all-tests.txt').read_text();assert ' failed' not in tests;test_count=int(re.search(r'(\d+) passed',tests).group(1))
v=dict(cpu_families=cpu_families,cpu_failures=cpu_failures,status='passed_expanded_v14_gates' if cpu_pass and native_pass else 'failed_expanded_v14_gates',cpu_gate=cpu_pass,native_gate=native_pass,cpu_profiles=profiles,native_families=native_summary,cpu_goals=sum(r['success'] for r in cpu),cpu_episodes=len(cpu),cpu_collisions=sum(r['collision'] for r in cpu),native_goals=sum(r['success'] for r in native),native_episodes=len(native),native_collisions=sum(r['collision'] for r in native),audit_passes=sum(a['passed'] for a in audit_rows),audited_executions=len(audit_rows),tests=test_count,native_failures=failures,model_sha256=frozen['model_sha256'])
atomic_json(R/'verdict.json',v);atomic_json(R/'trace_audit.json',dict(rows=audit_rows));atomic_json(B/'verdict.json',v)
for p in R.glob('*_regression.json'):shutil.copy2(p,B/p.name)
for f in ['head_on','crossing_loss','screened_approach']:
 for n in ['results.json','identity.json']:shutil.copy2(R/f'native_{f}'/n,B/f'native_{f}_{n}')
for n in ['trace_audit.json','all-tests.txt','resume-check.json','native-resume-check.json','default_smoke.json','promotion-guard.json']:
 if (R/n).exists():shutil.copy2(R/n,B/n)
atomic_json(B/'evidence_sha256.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.iterdir() if p.is_file() and p.name!='evidence_sha256.json'})
w=SummaryWriter(str(R/'qualification'))
for group,ss in [('regression',profiles),('native',native_summary)]:
 for x in ss:
  tag=f"{group}/{x.get('profile',x.get('family'))}";w.add_scalar(tag+'/success_fraction',x['goals']/x['episodes'],0);w.add_scalar(tag+'/collisions',x['collisions'],0)
w.close()
fig,axes=plt.subplots(1,2,figsize=(12,4))
for ax,ss,title in [(axes[0],profiles,'Earlier-family CPU regressions'),(axes[1],native_summary,'Expanded native Gazebo')]:
 labels=[x.get('profile',x.get('family')) for x in ss];ax.bar(labels,[x['goals']/x['episodes'] for x in ss],color=['#168b71' if x['passed'] else '#c05b52' for x in ss]);ax.axhline(.95,color='gray',linestyle='--');ax.set(ylim=(0,1.2),ylabel='Goal fraction',title=title);ax.tick_params(axis='x',rotation=15)
 for i,x in enumerate(ss):ax.text(i,min(1.025,x['goals']/x['episodes']+.025),f"{x['goals']}/{x['episodes']}\n{x['collisions']} collisions",ha='center',va='bottom',fontsize=8,bbox=dict(facecolor='white',edgecolor='none',alpha=.9,pad=1))
fig.tight_layout();fig.savefig('results/v14-expanded-summary.png',dpi=140);plt.close(fig)
lines=['# V14 expanded qualification results','',f"Outcome: **{v['status']}**. Frozen controller and PPO weights are unchanged.",'','| CPU profile | Goals | Collisions | Timeouts | Audits | Gate |','|---|---:|---:|---:|---:|---|']
for x in profiles:lines.append(f"| {x['profile']} | {x['goals']}/{x['episodes']} | {x['collisions']} | {x['timeouts']} | {x['audits_passed']}/{x['episodes']} | {x['passed']} |")
lines+=['','| Native family | Goals | Collisions | Timeouts | Min body clearance | Max arrival drift | Gate |','|---|---:|---:|---:|---:|---:|---|']
for x in native_summary:lines.append(f"| {x['family']} | {x['goals']}/20 | {x['collisions']} | {x['timeouts']} | {x['min_body_clearance_m']:.3f} m | {x['max_arrival_drift_m']:.3f} m | {x['passed']} |")
lines+=['',f"All {test_count} automated tests passed. Independently recomputed command audits passed {v['audit_passes']}/{v['audited_executions']} executions. The 60 new native worlds passed nominal-conflict and actor/static-clearance validation before execution. One execution per seed was accepted; failures were not retried for selection.",'','Earlier-family regression uses V14 with its independent acoustic sensor at the actual CPU world pose. The native plant uses physical LiDAR/IMU, contacts, motor/controller dynamics and independently approximated acoustic returns at current native positions. It does not feed true actor paths to control. No new PPO training or weights improvement is claimed.']
lines+=['','## CPU family detail','','| Profile | Family | Goals | Timeouts | Collisions |','|---|---|---:|---:|---:|']
for x in cpu_families:lines.append(f"| {x['profile']} | {x['family']} | {x['goals']}/{x['episodes']} | {x['timeouts']} | {x['collisions']} |")
if cpu_failures:
 lines+=['','## Retained CPU failures','']
 for f in cpu_failures:lines.append(f"- {f['profile']} / {f['family']} seed {f['seed']}: {'collision' if f['collision'] else 'timeout'} after {f['steps']} steps, final goal distance {f['distance_m']:.3f} m; audit passed {f['audit_passed']}, emergency cycles {f['emergency_cycles']}.")
if failures:
 lines+=['','## Retained native failures','']
 for f in failures:lines.append(f"- {f['family']} seed {f['seed']}: {'collision' if f['collision'] else 'timeout' if f['timeout'] else 'arrival contact'}, time {f['time_s']:.2f} s, mode {f['mode']}, LiDAR age {f['lidar_age_s']:.2f} s; audit passed {f['audit_passed']}.")
lines+=['','## Decision and limits','',('Both predeclared expanded gates passed. V14 is eligible to become the bounded single-drone lab default; original application flight defaults remain untouched.' if cpu_pass and native_pass else 'The expanded gate failed. V14 is not promoted; V10 remains the default within its original qualified scope. Initial V14 success remains valid for that smaller cohort, but does not cover these newly observed failures.'),'','Earlier-family native flights, arbitrary joint sensor failure, realistic acoustic wave propagation, dense crowds and real flight remain unqualified. Direct Gym policy/shield logic is in one process and is not process-fault isolation. This follow-up does not broaden those limits.','',('Next: test joint acoustic/LiDAR faults, then improve detour efficiency while retaining the independent emergency controller.' if cpu_pass and native_pass else 'Next: use the retained failed cases as development evidence, address safety-constrained progress/waiting in doorways and two-actor encounters, then evaluate a revised frozen controller on entirely new cohorts. Keep one drone.'),'','[Fixed protocol and reproducible commands](V14_EXPANDED_PROTOCOL.md)','','![Actual expanded results](results/v14-expanded-summary.png)','']
Path('V14_EXPANDED_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(v,indent=2))
