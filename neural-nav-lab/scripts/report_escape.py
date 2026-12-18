"""V13 immutable-cohort report, including failures and matched V11 control."""
import os,json,hashlib,shutil,re
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.escape_audit import verify_frozen,audit
from echorescue_nav.conflict_scenes import FAMILIES,make_scene
from echorescue_nav.training import atomic_json
R=Path('runs/escape_v13');B=Path('experiments/escape_v13');frozen=verify_frozen();cpu=[];native=[]
for p in R.glob('final_cpu*.json'):
 d=json.loads(p.read_text());assert d['identity']['model_sha256']==frozen['model_sha256'] and d['identity']['seed']==20100000000 and d['identity']['count']==30;cpu+=d['rows']
for mode in ['v11','v13']:
 p=R/f'final_native_{mode}';d=json.loads((p/'identity.json').read_text());assert d['controller']==mode and d['model_sha256']==frozen['model_sha256'] and d['seed']==20110000000 and d['count']==5;native+=json.loads((p/'results.json').read_text())
assert len(cpu)==180 and {(r['family'],r['seed'],r['controller']) for r in cpu}=={(f,s,b) for f in FAMILIES for s in range(20100000000,20100000030) for b in ['v11','v13']}
assert len(native)==30 and {(r['family'],r['seed'],r['controller']) for r in native}=={(f,s,b) for f in FAMILIES for s in range(20110000000,20110000005) for b in ['v11','v13']}
text=(R/'all-tests.txt').read_text();assert ' failed' not in text;tests=int(re.search(r'(\d+) passed',text).group(1));audits=[];summary=[]
for backend,rows in [('cpu',cpu),('native',native)]:
 for r in rows:audits.append(dict(backend=backend,controller=r['controller'],family=r['family'],seed=r['seed'],**audit(r['trace'],True)))
 for mode in ['v11','v13']:
  for f in FAMILIES:
   rs=[r for r in rows if r['controller']==mode and r['family']==f];aa=[a for a in audits if a['backend']==backend and a['controller']==mode and a['family']==f]
   summary.append(dict(backend=backend,controller=mode,family=f,episodes=len(rs),goals=sum(r['success'] for r in rs),collisions=sum(r['collision'] for r in rs),timeouts=sum(not r['success'] and not r['collision'] for r in rs),min_body_clearance_m=min(r['min_dynamic_clearance'] for r in rs),audit_passes=sum(a['passed'] for a in aa),max_actor_path_error_m=max(r.get('max_motion_error',0) for r in rs),arrival_hold_collisions=sum(r.get('hover',{}).get('collision',False) for r in rs),max_arrival_drift_m=max(r.get('hover',{}).get('displacement_m',0) for r in rs),max_arrival_speed_m_s=max(r.get('hover',{}).get('speed_m_s',0) for r in rs),return_interventions=sum(max(x.get('return_interventions',0) for x in r['trace']) for r in rs),return_best_effort_cycles=sum(max(x.get('return_best_effort',0) for x in r['trace']) for r in rs)))
gates={}
for mode in ['v11','v13']:
 s=[x for x in summary if x['controller']==mode]
 gates[mode]=all(x['goals']/x['episodes']>=.9 and x['collisions']==0 and x['min_body_clearance_m']>=.1 and x['audit_passes']==x['episodes'] and x['max_actor_path_error_m']<=.15 and x['arrival_hold_collisions']==0 and x['max_arrival_drift_m']<=.3 and x['max_arrival_speed_m_s']<=.2 for x in s) and all(sum(x['goals'] for x in s if x['backend']==b)/sum(x['episodes'] for x in s if x['backend']==b)>=.95 for b in ['cpu','native'])
returns=[]
for r in native:
 last=None;last_t=None;events=[]
 for x in r['trace']:
  v=np.array(x['actor_velocities'][0]);t=x['simulation_time']
  if np.linalg.norm(v)>=.25:
   if last is not None and np.dot(v,last)<0 and t-last_t<=.65:
    distance=float(np.linalg.norm(np.array(x['position'])-np.array(x['mover_positions'][0])));events.append(dict(time_s=t,drone_actor_distance_m=distance,after_outage=t>make_scene(r['family'],r['seed']).outages[-1][1]))
   last=v;last_t=t
 returns.append(dict(controller=r['controller'],family=r['family'],seed=r['seed'],reversals=events,near_post_outage_returns=sum(x['after_outage'] and x['drone_actor_distance_m']<=3 for x in events)))
failures=[dict(controller=r['controller'],family=r['family'],seed=r['seed'],time_s=r['trace'][-1]['simulation_time'],sensor_age_s=r['trace'][-1]['control_sensor_age'],trace_audit_passed=r['trace_audit_passed']) for r in native if r['collision']]
regressions=[]
for profile,expected in [('static',100),('v6',100),('v7',90),('v8',90),('v9',90)]:
 p=R/f'{profile}_regression.json'
 if p.exists():
  d=json.loads(p.read_text());rs=d['rows'];assert d['identity']['source_sha256']==frozen['source_sha256']
  regressions.append(dict(profile=profile,episodes=len(rs),expected=expected,goals=sum(x['success'] for x in rs),collisions=sum(x['collision'] for x in rs)))
regression_passed=len(regressions)==5 and all(x['episodes']==x['expected'] and x['goals']/x['episodes']>=.95 and x['collisions']==0 for x in regressions)
v=dict(earlier_family_regressions=regressions,earlier_family_regression_gate=regression_passed,status='passed_initial_escape_gate' if gates['v13'] else 'rejected_escape_gate',gates=gates,qualified_default='V10 within original scope; V13 is opt-in research',summary=summary,tests=tests,audit_passes=sum(a['passed'] for a in audits),audited_executions=len(audits),native_failures=failures,near_post_outage_return_cases=sum(r['controller']=='v13' and r['near_post_outage_returns']>0 for r in returns),model_sha256=frozen['model_sha256'])
atomic_json(R/'verdict.json',v);atomic_json(R/'trace_audit.json',dict(rows=audits));atomic_json(R/'return_encounters.json',dict(rows=returns))
for p in list(R.glob('final_cpu*.json'))+list(R.glob('*_regression.json')):shutil.copy2(p,B/p.name)
for name in ['verdict.json','trace_audit.json','return_encounters.json','all-tests.txt','resume-check.json','signed-regression.json']:
 if (R/name).exists():shutil.copy2(R/name,B/name)
for mode in ['v11','v13']:
 for n in ['results.json','identity.json']:shutil.copy2(R/f'final_native_{mode}'/n,B/f'final_native_{mode}_{n}')
atomic_json(B/'evidence_sha256.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.iterdir() if p.is_file() and p.name!='evidence_sha256.json'})
w=SummaryWriter(str(R/'qualification'))
for x in summary:
 tag=f"{x['backend']}/{x['controller']}/{x['family']}";w.add_scalar(tag+'/goals',x['goals'],0);w.add_scalar(tag+'/collisions',x['collisions'],0);w.add_scalar(tag+'/min_clearance_m',x['min_body_clearance_m'],0)
w.close()
fig,axes=plt.subplots(3,2,figsize=(11,10))
for i,f in enumerate(FAMILIES):
 for j,mode in enumerate(['v11','v13']):
  r=next(r for r in native if r['family']==f and r['controller']==mode and r['seed']==20110000000);tr=r['trace'];p=np.array([x['position'] for x in tr]);m=np.array([x['mover_positions'][0] for x in tr]);ax=axes[i,j];ax.plot(p[:,0],p[:,1],label='drone');ax.plot(m[:,0],m[:,1],label='actor');ax.scatter(*p[-1,:2],marker='x');stale=np.array([x['control_sensor_age']>.35 for x in tr]);ax.scatter(p[stale,0],p[stale,1],s=4,label='stale LiDAR',color='magenta');ax.set(xlim=(0,10),ylim=(0,10),xlabel='world X (m)',ylabel='world Y (m)',title=f"{f} · {mode} · {'goal' if r['success'] else 'collision' if r['collision'] else 'timeout'}");ax.set_aspect('equal');ax.legend(fontsize=7);ax.grid(alpha=.2)
fig.tight_layout();fig.savefig('results/escape-v13-comparison.png',dpi=140);plt.close(fig)
lines=['# V13 actual returning-obstacle results','',f"Outcome: **{v['status']}**. V10 remains the qualified default for its original scope.",'','| Backend | Controller | Family | Goals | Collisions | Timeouts | Min body clearance | Audit passes |','|---|---|---|---:|---:|---:|---:|---:|']
for x in summary:lines.append(f"| {x['backend']} | {x['controller']} | {x['family']} | {x['goals']}/{x['episodes']} | {x['collisions']} | {x['timeouts']} | {x['min_body_clearance_m']:.3f} m | {x['audit_passes']}/{x['episodes']} |")
s=[x for x in summary if x['controller']=='v13'];lines+=['',f"All {tests} automated tests passed. Independent audits passed {v['audit_passes']}/{v['audited_executions']} executions. The V13 return guard intervened {sum(x['return_interventions'] for x in s if x['backend']=='native')} native cycles; {sum(x['return_best_effort_cycles'] for x in s if x['backend']=='native')} were best-effort cycles without a candidate meeting its comfort target. This is not a collision-free safety proof.",'',f"Actual near returns (rapid actor reversal within 3 m after delivery resumed) occurred in {v['near_post_outage_return_cases']}/15 V13 native executions. Return-encounter timestamps and distances are retained separately. All 105 final worlds passed independent nominal-conflict and actor/static-clearance checks.",'','## What changed and what this establishes','','The PPO weights, world distribution, native plant and acoustic backup are unchanged. V13 adds a separate measured-track veto and escape rollout after LiDAR freshness release. Timestamped motion history survives short holds; long gaps expire. Compact-object uncertainty is propagated through 1.8 s candidate rollouts. Signed box distance distinguishes penetration depths; best-effort selection first maximizes minimum signed clearance and then breaks ties using terminal clearance. The prior nonnegative-distance V12 failure is retained separately and is now development evidence. The reproducible synthetic regression selects command [-0.5, 0, 0] toward the approaching envelope with V12, versus [0, 0.5, 0] laterally with V13; this verifies the scoring correction, not a physical safety proof. The guard can override a stop command when an approaching measured object would reach the held position. No actor labels, true trajectories or fault schedule are available to it. This is a controller revision, not a trained neural model improvement.','', 'The original V11 crossing collision remains retained. A development replay of unchanged V11 also reached its goal, so that failure is not deterministic under asynchronous native sensor scheduling. A successful V13 replay alone does not establish repair. The paired final cohort uses fresh seeds with one accepted execution per controller/seed; no best-of-replays selection.']
if gates['v11'] and gates['v13']:lines+=['','Both controllers passed this initial cohort. These counts do not demonstrate an improvement in success rate; the new guard behavior is supported by its unit tests and intervention telemetry.']
if regressions:
 lines+=['','## Earlier-family CPU regressions','']
 for x in regressions:lines.append(f"- {x['profile']}: {x['goals']}/{x['episodes']} goals, {x['collisions']} collisions ({x['expected']} planned).")
 lines+=['',f"Complete earlier-family regression gate passed: {regression_passed}. These are fresh CPU cases with the V13 guard and dense scans; earlier-family native qualification is separate.",'','Reproduce from the lab directory:','', '```bash']
 for profile,seed in [('static',20200000000),('v6',20210000000),('v7',20220000000),('v8',20230000000),('v9',20240000000)]:lines.append(f"PYTHONPATH=$PWD .venv/bin/python scripts/regress_escape.py --profile {profile} --model models/planner_ppo_v10/model.zip --seed {seed} --out runs/escape_v13/{profile}_regression.json")
 lines+=['```','']
if failures:
 lines+=['','## Retained native failures','']
 for f in failures:lines.append(f"- {f['controller']} {f['family']} seed {f['seed']}: collision at {f['time_s']:.2f} s; LiDAR age {f['sensor_age_s']:.2f} s, audit passed {f['trace_audit_passed']}.")
lines+=['','## Scope and next step','','These are bounded single-drone tests with working IMU/localization, horizontal actors, finite LiDAR and approximate analytic acoustic first returns. Heuristic track bounds do not infer intent or certify arbitrary hidden motion, joint sensor failure, dense crowds, realistic wave propagation or real aircraft. The new source and all evidence are separate from V10/V11.', '', (('Next: expand native qualification before making V13 a default; then test joint acoustic/LiDAR faults.' if regression_passed else 'Next: finish or resolve earlier-family regressions and expand native qualification before making V13 a default.') if gates['v13'] else 'Next: inspect the retained new failure, revise on development cases and freeze again before a different untouched cohort. Keep V10 as default and one drone.'),'','[Exact protocol and reproducible commands](ESCAPE_V13.md)','','![Actual fixed-first-seed native trajectories](results/escape-v13-comparison.png)','']
Path('ESCAPE_V13_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(v,indent=2))
