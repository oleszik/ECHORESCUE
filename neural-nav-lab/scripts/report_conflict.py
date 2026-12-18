"""Report frozen V11 paired cold results, including rejected candidates."""
import os,json,hashlib,shutil,re
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Circle
import numpy as np
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.conflict_audit import audit,verify_frozen
from echorescue_nav.conflict_scenes import FAMILIES,make_scene
from echorescue_nav.training import atomic_json
R=Path('runs/conflict_v11');B=Path('experiments/conflict_v11');frozen=verify_frozen()
files=list(R.glob('final_cpu*.json'));cpu=[]
for p in files:
 d=json.loads(p.read_text());assert d['identity']['model_sha256']==frozen['model_sha256'] and d['identity']['seed']==18100000000 and d['identity']['count']==30;cpu+=d['rows']
# Supports the documented single CPU file or disjoint per-family shards.
assert len(cpu)==180 and len({(r['family'],r['seed'],r['backup']) for r in cpu})==180
native=[]
for mode in ['hold','backup']:
 ident=json.loads((R/f'final_native_{mode}/identity.json').read_text());assert ident['model_sha256']==frozen['model_sha256'] and ident['seed']==18110000000 and ident['count']==5 and ident['backup']==(mode=='backup')
 native+=json.loads((R/f'final_native_{mode}/results.json').read_text())
assert len(native)==30 and len({(r['family'],r['seed'],r['backup']) for r in native})==30
assert {(r['family'],r['seed'],r['backup']) for r in cpu}=={(f,s,b) for f in FAMILIES for s in range(18100000000,18100000030) for b in [False,True]}
assert {(r['family'],r['seed'],r['backup']) for r in native}=={(f,s,b) for f in FAMILIES for s in range(18110000000,18110000005) for b in [False,True]}
test_text=(R/'all-tests.txt').read_text();assert ' failed' not in test_text;test_count=int(re.search(r'(\d+) passed',test_text).group(1))
summary=[];audits=[]
for backend,rows in [('cpu',cpu),('native',native)]:
 for row in rows:
  a=audit(row['trace'],row['backup']);audits.append(dict(backend=backend,family=row['family'],seed=row['seed'],backup=row['backup'],**a))
 for backup in [False,True]:
  for family in FAMILIES:
   rs=[r for r in rows if r['backup']==backup and r['family']==family]
   expected=30 if backend=='cpu' else 5;assert len(rs)==expected
   summary.append(dict(backend=backend,controller='acoustic_backup' if backup else 'stop_reacquire',family=family,episodes=len(rs),goals=sum(r['success'] for r in rs),collisions=sum(r['collision'] for r in rs),timeouts=sum(not r['success'] and not r['collision'] for r in rs),min_clearance_m=min(r['min_dynamic_clearance'] for r in rs),mean_steps=float(np.mean([r['steps'] for r in rs])),max_actor_path_error_m=max(r.get('max_motion_error',0) for r in rs),arrival_hold_collisions=sum(bool(r.get('hover',{}).get('collision',False)) for r in rs),max_arrival_drift_m=max((r.get('hover',{}).get('displacement_m',0) for r in rs),default=0),max_arrival_speed_m_s=max((r.get('hover',{}).get('speed_m_s',0) for r in rs),default=0),audit_passes=sum(a['passed'] for a in audits if a['backend']==backend and a['backup']==backup and a['family']==family)))
failures=[]
for r in native:
 if r['backup'] and r['collision']:
  last=r['trace'][-1];scene=make_scene(r['family'],r['seed']);end=scene.outages[-1][1]
  failures.append(dict(family=r['family'],seed=r['seed'],collision_time_s=last['simulation_time'],outage_end_s=end,control_lidar_age_s=last['control_sensor_age'],mode=last['mode'],phase='after LiDAR delivery resumed' if last['simulation_time']>end and last['control_sensor_age']<=.35 else 'during stale LiDAR',safe_command=last['safe_command'],trace_audit_passed=r['trace_audit_passed']))
gates={}
for backup in [False,True]:
 s=[x for x in summary if x['controller']==('acoustic_backup' if backup else 'stop_reacquire')]
 passed=all(x['goals']/x['episodes']>=.9 and x['collisions']==0 and x['min_clearance_m']>=.1 and x['audit_passes']==x['episodes'] and x['max_actor_path_error_m']<=.15 and x['arrival_hold_collisions']==0 and x['max_arrival_drift_m']<=.3 and x['max_arrival_speed_m_s']<=.2 for x in s)
 passed=passed and all(sum(x['goals'] for x in s if x['backend']==b)/sum(x['episodes'] for x in s if x['backend']==b)>=.95 for b in ['cpu','native'])
 gates['acoustic_backup' if backup else 'stop_reacquire']=bool(passed)
verdict=dict(native_backup_failures=failures,status='passed_initial_near_conflict_gate' if gates['acoustic_backup'] else 'rejected_near_conflict_gate',qualified_default='V10, within its original bounded scope',gates=gates,summary=summary,audit_passes=sum(a['passed'] for a in audits),audited_executions=len(audits),model_sha256=frozen['model_sha256'])
atomic_json(R/'trace_audit.json',dict(rows=audits));atomic_json(R/'verdict.json',verdict)
for name in ['final_cpu.json','final_cpu_head_on.json','final_cpu_crossing_loss.json','final_cpu_screened_approach.json','trace_audit.json','verdict.json','all-tests.txt','resume-check.json']:
 if (R/name).exists():shutil.copy2(R/name,B/name)
for mode in ['hold','backup']:
 shutil.copy2(R/f'final_native_{mode}/results.json',B/f'final_native_{mode}.json');shutil.copy2(R/f'final_native_{mode}/identity.json',B/f'final_native_{mode}_identity.json')
atomic_json(B/'evidence_sha256.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.iterdir() if p.is_file() and p.name!='evidence_sha256.json'})
w=SummaryWriter(str(R/'qualification'))
for x in summary:
 key=f"{x['backend']}/{x['controller']}/{x['family']}";w.add_scalar(key+'/success_fraction',x['goals']/x['episodes'],0);w.add_scalar(key+'/collisions',x['collisions'],0);w.add_scalar(key+'/min_body_clearance_m',x['min_clearance_m'],0)
w.close()
fig,axes=plt.subplots(3,2,figsize=(12,10))
for i,family in enumerate(FAMILIES):
 for j,backup in enumerate([False,True]):
  # Fixed first cold seed, not a best-flight selection.
  r=next(r for r in native if r['family']==family and r['backup']==backup and r['seed']==18110000000);t=r['trace'];p=np.array([x['position'] for x in t]);m=np.array([x['mover_positions'][0] for x in t]);ax=axes[i,j];scene=make_scene(family,r['seed'])
  for lo,hi in scene.boxes[6:]:ax.add_patch(Rectangle(lo[:2],*(hi-lo)[:2],color='gray',alpha=.5))
  half=scene.movers[0].half;ax.add_patch(Rectangle(m[-1,:2]-half[:2],*(2*half)[:2],color='purple',alpha=.2));ax.add_patch(Circle(p[-1,:2],.22,color='blue',alpha=.2))
  stale=np.array([x['control_sensor_age']>.35 for x in t]);ax.scatter(p[stale,0],p[stale,1],s=5,color='magenta',label='stale LiDAR');ax.plot(p[:,0],p[:,1],label='drone');ax.plot(m[:,0],m[:,1],label='actor');ax.scatter(*p[0,:2],marker='o');ax.scatter(*p[-1,:2],marker='x');ax.set(xlim=(0,10),ylim=(0,10),xlabel='world X (m)',ylabel='world Y (m)',title=f"{family}: {'acoustic backup' if backup else 'stop/reacquire'} · {'goal' if r['success'] else 'collision' if r['collision'] else 'timeout'}");ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=7)
fig.tight_layout();fig.savefig('results/conflict-v11-comparison.png',dpi=140);plt.close(fig)
if failures:
 r=next(r for r in native if r['backup'] and r['collision']);t=r['trace'];time=np.array([x['simulation_time'] for x in t]);p=np.array([x['position'] for x in t]);m=np.array([x['mover_positions'][0] for x in t]);scene=make_scene(r['family'],r['seed']);gap=np.linalg.norm(np.maximum(np.abs(p-m)-scene.movers[0].half,0),axis=1)-.22
 fig,axes=plt.subplots(1,3,figsize=(14,4));axes[0].plot(p[:,0],p[:,1],label='drone');axes[0].plot(m[:,0],m[:,1],label='actor');axes[0].scatter(*p[-1,:2],color='red',label='collision');axes[0].set_aspect('equal');axes[0].legend();axes[0].set(xlabel='world X (m)',ylabel='world Y (m)')
 axes[1].plot(time,gap);axes[1].axhline(0,color='red',linestyle='--');axes[1].set(xlabel='simulation time (s)',ylabel='body-to-actor clearance (m)')
 axes[2].plot(time,[x['control_sensor_age'] for x in t]);axes[2].axhline(.35,color='red',linestyle='--');axes[2].set(xlabel='simulation time (s)',ylabel='control LiDAR age (s)')
 for ax in axes[1:]:
  for a,b in scene.outages:ax.axvspan(a,b,color='gray',alpha=.2)
 fig.suptitle(f"Retained native failure: {r['family']} seed {r['seed']}");fig.tight_layout();fig.savefig('results/conflict-v11-failure.png',dpi=140);plt.close(fig)

lines=['# V11 actual near-conflict comparison','',f"Outcome: **{verdict['status']}**. V10 remains the qualified default within its original scope.",'','| Backend | Controller | Scenario | Goals | Collisions | Timeouts | Min body clearance | Audit passes |','|---|---|---|---:|---:|---:|---:|---:|']
for x in summary:lines.append(f"| {x['backend']} | {x['controller']} | {x['family']} | {x['goals']}/{x['episodes']} | {x['collisions']} | {x['timeouts']} | {x['min_clearance_m']:.3f} m | {x['audit_passes']}/{x['episodes']} |")
if failures:
 lines+=['','## Native backup failure evidence','']
 for f in failures:lines.append(f"- `{f['family']}` seed {f['seed']}: collision at {f['collision_time_s']:.2f} s, {f['phase']}; outage ended at {f['outage_end_s']:.2f} s, control LiDAR age {f['control_lidar_age_s']:.2f} s, mode `{f['mode']}`. The command-contract audit passed. This exposes a handoff/normal motion-avoidance limitation, not an acoustic freshness violation.")
lines+=['',f"All {test_count} automated tests passed. All {len(audits)} executions were independently audited for modality freshness, backup command limits and LiDAR reacquisition/ramp rules. Audit compliance does not imply collision freedom.",'','These paired evaluations use identical frozen PPO weights; no new PPO training or learned acoustic policy is claimed. This compares LiDAR-only stop/reacquire with LiDAR plus acoustic emergency backup, not an acoustic-only full-flight navigation policy. Development revisions and CPU/native failures remain in `runs/conflict_v11`. Frozen controller sources and final evidence checksums are in `experiments/conflict_v11`.', '', 'The physical tests use native LiDAR, IMU, multicopter dynamics, contacts and relative swept collisions. Acoustics are independently simulated from current physical geometry, with noisy sparse cones, dropout and quantized time of flight. This is not a realistic wave-propagation validation. IMU/localization remain available. Failures here extend the tested scope beyond the earlier V10 qualification; that earlier result does not cover near-contact blindness.','', 'A wider final cohort must be used for any revised controller. Do not tune on these final seeds. Before promotion, complete earlier-family regression and larger native qualification. Multiple drones and real flight remain deferred.', '', ('Next: expand the native cohort and run earlier-family regressions before promoting acoustic backup; then add joint acoustic/LiDAR faults.' if gates['acoustic_backup'] else 'Next: debug post-recovery handoff and returning-actor avoidance using the retained failure as development evidence, then freeze a revised controller and test a new cold cohort. Do not promote this candidate or add a second drone yet.'), '', '[Reproducible commands and protocol](CONFLICT_V11.md)', '', '![Actual first-seed native trajectories](results/conflict-v11-comparison.png)','']
if failures:lines+=['![Retained native failure, gray is delivery outage](results/conflict-v11-failure.png)','']
Path('CONFLICT_V11_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(verdict,indent=2))
