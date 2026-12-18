"""Evaluate the fixed Simulation Release 1.0 gates without moving thresholds."""
import os,json,hashlib,shutil,re
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.mission_audit import verify_frozen,audit
from echorescue_nav.training import atomic_json
R=Path('runs/simulation_release_1');B=Path('experiments/simulation_release_1');f=verify_frozen();g=f['gates'];cpu=[];native=[];profiles=[];families=[];audits=[];failures=[]
for profile,c in f['cpu'].items():
 d=json.loads((R/f'cpu_{profile}.json').read_text());rows=d['rows'];i=d['identity'];assert i['profile']==profile and i['seed']==c['seed'] and i['count']==c['count'] and i['families']==c['families'] and i['evaluator_sha256']==f['source_sha256']['scripts/eval_mission.py'] and i['model_sha256']==f['model_sha256']
 assert len(rows)==len(c['families'])*c['count'] and {(r['family'],r['seed']) for r in rows}=={(fa,s) for fa in c['families'] for s in range(c['seed'],c['seed']+c['count'])}
 aa=[audit(r['trace']) for r in rows]
 for r,a in zip(rows,aa):
  audits.append(dict(backend='cpu',profile=profile,family=r['family'],seed=r['seed'],**a))
  if not r['success']:failures.append(dict(backend='cpu',profile=profile,family=r['family'],seed=r['seed'],collision=r['collision'],steps=r['steps'],goal_distance=r['distance']))
 for family in c['families']:
  rr=[r for r in rows if r['family']==family];families.append(dict(profile=profile,family=family,episodes=len(rr),goals=sum(r['success'] for r in rr),collisions=sum(r['collision'] for r in rr)))
 x=dict(profile=profile,episodes=len(rows),goals=sum(r['success'] for r in rows),collisions=sum(r['collision'] for r in rows),audits_passed=sum(a['passed'] for a in aa),timeouts=sum(not r['success'] and not r['collision'] for r in rows));x['passed']=x['goals']/x['episodes']>=g['cpu_profile_goals'] and x['collisions']==0 and x['audits_passed']==len(rows) and all(z['goals']/z['episodes']>=g['cpu_family_goals'] for z in families if z['profile']==profile);profiles.append(x);cpu+=rows
ns=[]
for group,c in f['native'].items():
 p=R/f'native_{group}';rows=json.loads((p/'results.json').read_text());i=json.loads((p/'identity.json').read_text());assert i['scene_profile']==c['profile'] and i['families']==[c['family']] and i['seed']==c['seed'] and i['count']==c['count'] and i['evaluator_sha256']==f['source_sha256']['scripts/physical_mission.py'] and i['model_sha256']==f['model_sha256']
 assert len(rows)==c['count'] and {(r['family'],r['seed']) for r in rows}=={(c['family'],s) for s in range(c['seed'],c['seed']+c['count'])}
 aa=[audit(r['trace']) for r in rows]
 for r,a in zip(rows,aa):
  audits.append(dict(backend='native',profile=c['profile'],family=r['family'],seed=r['seed'],**a))
  if not r['success'] or r.get('hover',{}).get('collision',False):failures.append(dict(backend='native',profile=c['profile'],family=r['family'],seed=r['seed'],collision=r['collision'],steps=r['steps'],goal_distance=r['distance']))
 holds=[r['hover'] for r in rows if r['success']];x=dict(group=group,profile=c['profile'],family=c['family'],episodes=len(rows),goals=sum(r['success'] for r in rows),collisions=sum(r['collision'] for r in rows),timeouts=sum(not r['success'] and not r['collision'] for r in rows),audits_passed=sum(a['passed'] for a in aa),min_body_clearance_m=min(r['min_dynamic_clearance'] for r in rows),max_actor_path_error_m=max(r['max_motion_error'] for r in rows),hold_collisions=sum(h['collision'] for h in holds),max_arrival_drift_m=max((h['displacement_m'] for h in holds),default=0),max_arrival_speed_m_s=max((h['speed_m_s'] for h in holds),default=0),mean_simulation_time_s=float(np.mean([r['trace'][-1]['simulation_time'] for r in rows])))
 x['passed']=x['goals']/x['episodes']>=g['native_family_goals'] and x['collisions']==0 and x['audits_passed']==len(rows) and x['min_body_clearance_m']>=g['min_body_clearance_m'] and x['max_actor_path_error_m']<=g['max_actor_path_error_m'] and x['hold_collisions']==0 and x['max_arrival_drift_m']<=g['max_arrival_drift_m'] and x['max_arrival_speed_m_s']<=g['max_arrival_speed_m_s'];ns.append(x);native+=rows
assert len(cpu)==560 and len(native)==80 and json.loads((B/'scenario_validation.json').read_text())['passed']
cpu_pass=all(x['passed'] for x in profiles);native_pass=all(x['passed'] for x in ns) and all(sum(x['goals'] for x in ns if x['profile']==p)/sum(x['episodes'] for x in ns if x['profile']==p)>=g['native_group_goals'] for p in ['near','v6'])
t=(R/'all-tests.txt').read_text();assert ' failed' not in t;tests=int(re.search(r'(\d+) passed',t).group(1))
v=dict(status='passed_simulation_release_gates' if cpu_pass and native_pass else 'failed_simulation_release_gates',cpu_gate=cpu_pass,native_gate=native_pass,cpu_profiles=profiles,cpu_families=families,native_groups=ns,cpu_goals=sum(r['success'] for r in cpu),cpu_episodes=len(cpu),cpu_collisions=sum(r['collision'] for r in cpu),native_goals=sum(r['success'] for r in native),native_episodes=len(native),native_collisions=sum(r['collision'] for r in native),audit_passes=sum(a['passed'] for a in audits),audited_executions=len(audits),tests=tests,failures=failures,model_sha256=f['model_sha256'])
atomic_json(R/'verdict.json',v);atomic_json(B/'verdict.json',v);atomic_json(R/'trace_audit.json',dict(rows=audits))
for p in R.glob('cpu_*.json'):shutil.copy2(p,B/p.name)
for group in f['native']:
 for name in ['results.json','identity.json']:shutil.copy2(R/f'native_{group}'/name,B/f'native_{group}_{name}')
for name in ['all-tests.txt','trace_audit.json','resume-check.json','native-resume-check.json']:
 if (R/name).exists():shutil.copy2(R/name,B/name)
atomic_json(B/'evidence_sha256.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.iterdir() if p.is_file() and p.name!='evidence_sha256.json'})
w=SummaryWriter(str(R/'qualification'))
for group,ss in [('cpu',profiles),('native',ns)]:
 for x in ss:
  tag=f"{group}/{x.get('group',x.get('profile'))}";w.add_scalar(tag+'/success_fraction',x['goals']/x['episodes'],0);w.add_scalar(tag+'/collisions',x['collisions'],0)
w.close()
fig,axes=plt.subplots(1,2,figsize=(13,4))
for ax,ss,title in [(axes[0],profiles,'CPU release profiles'),(axes[1],ns,'Native release groups')]:
 ax.bar([x.get('group',x.get('profile')) for x in ss],[x['goals']/x['episodes'] for x in ss],color=['#17866a' if x['passed'] else '#b85050' for x in ss]);ax.axhline(.95,color='gray',linestyle='--');ax.set(ylim=(0,1.2),ylabel='Goal fraction',title=title);ax.tick_params(axis='x',rotation=20)
 for j,x in enumerate(ss):ax.text(j,x['goals']/x['episodes']+.025,f"{x['goals']}/{x['episodes']}\n{x['collisions']} collisions",ha='center',va='bottom',fontsize=8,bbox=dict(facecolor='white',edgecolor='none',alpha=.9,pad=1))
fig.tight_layout();fig.savefig('results/simulation-release-1-summary.png',dpi=140);plt.close(fig)
lines=['# EchoRescue Simulation Release 1.0 — actual qualification','',f"Outcome: **{v['status']}**. The target and stop rule were fixed before this cohort.",'','| CPU profile | Goals | Collisions | Timeouts | Audits | Profile + family gates |','|---|---:|---:|---:|---:|---|']
for x in profiles:lines.append(f"| {x['profile']} | {x['goals']}/{x['episodes']} | {x['collisions']} | {x['timeouts']} | {x['audits_passed']}/{x['episodes']} | {x['passed']} |")
lines+=['','| Native group | Goals | Collisions | Min body clearance | Max arrival drift | Gate |','|---|---:|---:|---:|---:|---|']
for x in ns:lines.append(f"| {x['group']} | {x['goals']}/{x['episodes']} | {x['collisions']} | {x['min_body_clearance_m']:.3f} m | {x['max_arrival_drift_m']:.3f} m | {x['passed']} |")
lines+=['',f"All {tests} automated tests passed. Independent command audits passed {v['audit_passes']}/{v['audited_executions']} executions. All 80 native worlds passed nominal-conflict/static-clearance validation before evaluation. Accepted executions were not retried or selected for better outcomes.",'','## What changed','','V15 adds the requested mission command to the existing safety-scored candidate set, and prefers the closest feasible command only after normal LiDAR recovery has completed. Safe waiting can then beat unnecessary retreat while traffic passes. Reacquisition/ramp emergency selection, freshness limits, speed caps, rollout geometry and clearance thresholds remain unchanged. Infeasible requested commands are rejected. The policy still has no true actor paths, identities or obstacle geometry.','', 'All 14 retained V14 failures reached the goal in development, without collision, but those selected failures are not release qualification. This release uses new seeds. PPO weights remain the retained V10/V8 weights: no new training improvement is claimed. The change is the interaction between the learned local follower and independent safety selection.','', '## CPU family detail','','| Profile | Family | Goals | Collisions |','|---|---|---:|---:|']
for x in families:lines.append(f"| {x['profile']} | {x['family']} | {x['goals']}/{x['episodes']} | {x['collisions']} |")
if failures:
 lines+=['','## Retained failed release cases','']
 for x in failures:lines.append(f"- {x['backend']} {x['profile']} / {x['family']} seed {x['seed']}: {'collision' if x['collision'] else 'timeout/arrival failure'}, steps {x['steps']}, goal distance {x['goal_distance']:.3f} m.")
lines+=['','## Release scope and stop rule','','This is a finished **single-drone simulator release target**, not a real-aircraft certification. It covers the bounded rooms, scripted actors, sensor/pose assumptions and VM configuration in [RELEASE_TARGET.md](RELEASE_TARGET.md). Earlier-family static native flights, arbitrary joint sensor loss, localization failure, crowds, multiple drones and realistic acoustic propagation remain outside scope. Policy and safety logic share a process in the direct Gym backend; it is not process-fault isolation.','',('All declared cold gates passed. Package/install smoke checks and integrity verification complete the release; do not add harder scenarios as new mandatory release gates.' if cpu_pass and native_pass else 'A declared gate failed. Keep the previous qualified default; fix using development evidence and freeze new source/seeds before another qualification attempt.'),'','![Actual release results](results/simulation-release-1-summary.png)','']
Path('SIMULATION_RELEASE_1_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(v,indent=2))
