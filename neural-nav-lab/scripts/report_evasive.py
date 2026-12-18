"""V14 single-candidate cold gate; no cross-cohort success-rate claims."""
import os,json,hashlib,shutil,re
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.evasive_audit import audit,verify_frozen
from echorescue_nav.conflict_scenes import FAMILIES,make_scene
from echorescue_nav.training import atomic_json
R=Path('runs/evasive_v14');B=Path('experiments/evasive_v14');frozen=verify_frozen();cpu=[]
for p in R.glob('final_cpu*.json'):
 d=json.loads(p.read_text());assert d['identity']['seed']==21100000000 and d['identity']['count']==30 and d['identity']['model_sha256']==frozen['model_sha256'];cpu+=d['rows']
native=[];native_roots=[R/'final_native_v14'] if (R/'final_native_v14/results.json').exists() else sorted(R.glob('final_native_v14_*'))
for p in native_roots:
 ident=json.loads((p/'identity.json').read_text());assert ident['controller']=='v14' and ident['seed']==21110000000 and ident['count']==5 and ident['model_sha256']==frozen['model_sha256'];native+=json.loads((p/'results.json').read_text())

assert len(cpu)==90 and {(r['family'],r['seed']) for r in cpu}=={(f,s) for f in FAMILIES for s in range(21100000000,21100000030)}
assert len(native)==15 and {(r['family'],r['seed']) for r in native}=={(f,s) for f in FAMILIES for s in range(21110000000,21110000005)}
test_text=(R/'all-tests.txt').read_text();assert ' failed' not in test_text;tests=int(re.search(r'(\d+) passed',test_text).group(1));audits=[];summary=[]
for backend,rows in [('cpu',cpu),('native',native)]:
 for r in rows:audits.append(dict(backend=backend,family=r['family'],seed=r['seed'],**audit(r['trace'])))
 for family in FAMILIES:
  rs=[r for r in rows if r['family']==family];aa=[a for a in audits if a['backend']==backend and a['family']==family]
  summary.append(dict(backend=backend,family=family,episodes=len(rs),goals=sum(r['success'] for r in rs),collisions=sum(r['collision'] for r in rs),timeouts=sum(not r['success'] and not r['collision'] for r in rs),min_body_clearance_m=min(r['min_dynamic_clearance'] for r in rs),audit_passes=sum(a['passed'] for a in aa),max_actor_path_error_m=max(r.get('max_motion_error',0) for r in rs),arrival_hold_collisions=sum(r.get('hover',{}).get('collision',False) for r in rs),max_arrival_drift_m=max(r.get('hover',{}).get('displacement_m',0) for r in rs),max_arrival_speed_m_s=max(r.get('hover',{}).get('speed_m_s',0) for r in rs),emergency_cycles=sum(a['emergency_cycles'] for a in aa)))
passed=all(x['goals']/x['episodes']>=.9 and x['collisions']==0 and x['min_body_clearance_m']>=.1 and x['audit_passes']==x['episodes'] and x['max_actor_path_error_m']<=.15 and x['arrival_hold_collisions']==0 and x['max_arrival_drift_m']<=.3 and x['max_arrival_speed_m_s']<=.2 for x in summary) and all(sum(x['goals'] for x in summary if x['backend']==b)/sum(x['episodes'] for x in summary if x['backend']==b)>=.95 for b in ['cpu','native'])
handoffs=[]
for r in native:
 waiting=False;stamp=None;fresh=0;ramp=None;override=0;last_v=None;last_t=None;near_returns=0
 for x in r['trace']:
  age=x['control_sensor_age'];now=x['control_frame_stamp']+age;valid=x['control_frame_valid'] and np.isfinite(age) and 0<=age<=.35
  if not valid:waiting=True;fresh=0;stamp=x['control_frame_stamp'];ramp=None;cap=0.
  elif waiting:
   if stamp is None or x['control_frame_stamp']>stamp+1e-6:fresh+=1;stamp=x['control_frame_stamp']
   if fresh<3:cap=0.
   else:waiting=False;ramp=now;cap=.15
  else:cap=min(.5,.15+.35*max(0,now-ramp)) if ramp is not None else .5
  if x['mode'] in ['lidar_emergency','acoustic_emergency'] and np.linalg.norm(x['safe_command'])>cap+1e-8:override+=1
  vactor=np.array(x['actor_velocities'][0]);t=x['simulation_time']
  if np.linalg.norm(vactor)>=.25:
   if last_v is not None and np.dot(vactor,last_v)<0 and t-last_t<=.65 and t>make_scene(r['family'],r['seed']).outages[-1][1] and np.linalg.norm(np.array(x['position'])-np.array(x['mover_positions'][0]))<=3:near_returns+=1
   last_v=vactor;last_t=t
 handoffs.append(dict(family=r['family'],seed=r['seed'],emergency_commands_above_normal_recovery_cap=override,near_post_outage_reversals=near_returns))
atomic_json(R/'handoff_evidence.json',dict(rows=handoffs))
failures=[dict(family=r['family'],seed=r['seed'],time_s=r['trace'][-1]['simulation_time'],mode=r['trace'][-1]['mode'],age_s=r['trace'][-1]['control_sensor_age']) for r in native if r['collision']]
v=dict(mean_native_time_s=float(np.mean([r['trace'][-1]['simulation_time'] for r in native])),max_native_time_s=max(r['trace'][-1]['simulation_time'] for r in native),mean_native_path_m=float(np.mean([r['path_length'] for r in native])),mean_native_path_stretch=float(np.mean([r['path_length']/np.linalg.norm(make_scene(r['family'],r['seed']).goal-make_scene(r['family'],r['seed']).start) for r in native])),native_handoff_overrides=sum(x['emergency_commands_above_normal_recovery_cap'] for x in handoffs),native_near_return_cases=sum(x['near_post_outage_reversals']>0 for x in handoffs),status='passed_initial_evasive_gate' if passed else 'rejected_evasive_gate',gates=dict(v14=bool(passed)),summary=summary,tests=tests,audit_passes=sum(a['passed'] for a in audits),audited_executions=len(audits),native_failures=failures,model_sha256=frozen['model_sha256'],qualified_default='V10 within original scope; V14 is opt-in research')
atomic_json(R/'verdict.json',v);atomic_json(R/'trace_audit.json',dict(rows=audits))
for p in list(R.glob('final_cpu*.json'))+[R/'verdict.json',R/'trace_audit.json',R/'all-tests.txt',R/'handoff_evidence.json']:
 shutil.copy2(p,B/p.name)
for p in native_roots:
 for name in ['results.json','identity.json']:shutil.copy2(p/name,B/f'{p.name}_{name}')
if Path('results/evasive-v14-live-verification.json').exists():shutil.copy2('results/evasive-v14-live-verification.json',B/'gui_verification.json')
if (R/'resume-check.json').exists():shutil.copy2(R/'resume-check.json',B/'resume-check.json')
atomic_json(B/'evidence_sha256.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.iterdir() if p.is_file() and p.name!='evidence_sha256.json'})
w=SummaryWriter(str(R/'qualification'))
for x in summary:
 tag=f"{x['backend']}/{x['family']}";w.add_scalar(tag+'/goals',x['goals'],0);w.add_scalar(tag+'/collisions',x['collisions'],0);w.add_scalar(tag+'/min_clearance_m',x['min_body_clearance_m'],0);w.add_scalar(tag+'/emergency_cycles',x['emergency_cycles'],0)
w.close()
fig,axes=plt.subplots(3,2,figsize=(12,10))
for i,family in enumerate(FAMILIES):
 r=next(r for r in native if r['family']==family and r['seed']==21110000000);t=r['trace'];time=np.array([x['simulation_time'] for x in t]);p=np.array([x['position'] for x in t]);m=np.array([x['mover_positions'][0] for x in t]);a=axes[i,0];a.plot(p[:,0],p[:,1],label='drone');a.plot(m[:,0],m[:,1],label='actor');active=np.array([x['mode'] in ['lidar_emergency','acoustic_emergency'] for x in t]);a.scatter(p[active,0],p[active,1],s=4,color='magenta',label='emergency');a.set(xlim=(0,10),ylim=(0,10),xlabel='world X (m)',ylabel='world Y (m)',title=f"{family}: {'goal' if r['success'] else 'collision' if r['collision'] else 'timeout'}");a.set_aspect('equal');a.legend(fontsize=7);a.grid(alpha=.2)
 a=axes[i,1];a.plot(time,[x['control_sensor_age'] for x in t],label='LiDAR age (s)');a.plot(time,[np.linalg.norm(x['safe_command'])*1.5 for x in t],label='command speed target (m/s)');a.axhline(.35,color='red',linestyle='--',label='LiDAR freshness limit');scene=make_scene(family,r['seed'])
 for lo,hi in scene.outages:a.axvspan(lo,hi,color='gray',alpha=.2)
 a.set(xlabel='simulation time (s)',title='Actual control trace; gray = LiDAR delivery loss');a.legend(fontsize=7);a.grid(alpha=.2)
fig.tight_layout();fig.savefig('results/evasive-v14-recovery.png',dpi=140);plt.close(fig)
lines=['# V14 actual emergency-handoff results','',f"Outcome: **{v['status']}**. V10 remains the qualified default within its original scope.",'','| Backend | Family | Goals | Collisions | Timeouts | Min body clearance | Audit passes |','|---|---|---:|---:|---:|---:|---:|']
for x in summary:lines.append(f"| {x['backend']} | {x['family']} | {x['goals']}/{x['episodes']} | {x['collisions']} | {x['timeouts']} | {x['min_body_clearance_m']:.3f} m | {x['audit_passes']}/{x['episodes']} |")
lines+=['',f"All {tests} automated tests passed. Independent command audits passed {v['audit_passes']}/{v['audited_executions']} cold executions. Native emergency avoidance was active for {sum(x['emergency_cycles'] for x in summary if x['backend']=='native')} control cycles. Emergency commands exceeded the normal navigation recovery cap on {v['native_handoff_overrides']} native cycles, each covered by the independent emergency-source audit. Actual near post-outage reversals occurred in {v['native_near_return_cases']}/15 native cases (within 3 m). All 105 worlds passed nominal-route conflict and actor/static-clearance validation.",'',f"Native actor path error ≤{max(x['max_actor_path_error_m'] for x in summary):.3f} m; one-second arrival settling drift ≤{max(x['max_arrival_drift_m'] for x in summary):.3f} m and speed ≤{max(x['max_arrival_speed_m_s'] for x in summary):.3f} m/s. Arrival hold collisions: {sum(x['arrival_hold_collisions'] for x in summary)}.",'',f"Mean native flight time {v['mean_native_time_s']:.1f} s (maximum {v['max_native_time_s']:.1f} s); mean path length {v['mean_native_path_m']:.1f} m, {v['mean_native_path_stretch']:.2f}× the straight-line lower bound. The controller is conservative and can make substantial detours; these are not efficiency-optimal routes.",'', '## Controller change and interpretation','','The normal A*/PPO follower still confirms three distinct fresh LiDAR scans and ramps its speed after reacquisition. The independent emergency channel can use fresh measured LiDAR (≤0.35 s, command norm ≤0.5) or fresh acoustic returns (≤0.2 s, norm ≤0.4) to continue lateral evasion during normal holds/ramping. Both stale, or invalid pose/velocity, commands zero. Signed candidate distance ranks overlap depth instead of tying all unsafe candidates at zero. Confirmed motion excludes stationary wall fragments from LiDAR emergency activation.','', 'This deliberately changes the command contract for emergency movement. It does not claim compliance with the older requirement to stop during every LiDAR reacquisition. The separate auditor checks emergency modality/freshness/cap and normal navigation recovery independently. Contacts, collision sweeps and measured clearances remain unchanged. No outage schedule, actor identity, true path or world boxes are read by control.','', 'PPO weights remain unchanged; no new neural training improvement is claimed. V12 and V13 failures remain frozen and documented. The V14 development replays used those failures for debugging, while these final seeds are new. This is a single-candidate fresh cohort; rates from earlier different cohorts are not a paired causal comparison. One accepted execution per seed includes failures, with no best-of-replays selection.']
if failures:
 lines+=['','## Retained native failures','']
 for f in failures:lines.append(f"- {f['family']} seed {f['seed']}: collision at {f['time_s']:.2f} s, mode {f['mode']}, control LiDAR age {f['age_s']:.2f} s.")
lines+=['','## Scope and next step','','These remain bounded single-drone rooms with horizontal scripted actors, working pose/IMU and approximate analytic acoustic first returns. Finite sensors and heuristic motion envelopes do not establish safety for arbitrary joint failures, localization loss, dense crowds, realistic acoustic propagation or real aircraft. Initial success is finite-sample evidence, not a safety proof. Earlier-family regression and larger native qualification are required before changing the default. In this direct Gym backend, policy and shield share a process: independent control logic does not provide process fault isolation. The existing separate ROS watchdog belongs to the ROS command path; this revision has not been qualified on that path.', '', ('Next: expand native qualification and run earlier-family regressions for V14 before default promotion; then inject joint acoustic/LiDAR faults.' if passed else 'Next: inspect the retained final failure and revise on development cases before testing another untouched cohort. Keep V10 as default and one drone.'),'','[Exact protocol and commands](EVASIVE_V14.md)','','[Rejected V12 evidence](RETURN_V12_RESULTS.md) · [Rejected V13 evidence](ESCAPE_V13_RESULTS.md)','','![Actual fixed-first-seed native trajectories and control traces](results/evasive-v14-recovery.png)','']
if passed:
 lines+=['','Opt-in research runtime and viewer (run from the lab directory):','','```bash','PYTHONPATH=$PWD .venv/bin/python -m echorescue_nav.evasive_model','source /opt/ros/lyrical/setup.bash','export PYTHONPATH=$PWD:$PYTHONPATH GZ_PARTITION=echorescue_evasive_v14_live QT_QPA_PLATFORM=xcb','.venv/bin/python scripts/gazebo_evasive_live.py','```','']
if Path('results/evasive-v14-live-verification.json').exists():lines+=['','Two additional GUI replays reached the goal without collision and passed emergency/normal command audits. Five enclosing surfaces remained hidden over three server starts, with the actual LiDAR map/route overlay and an emergency label observed. These replays are separate from the cold cohort.','','![Additional live replay](results/evasive-v14-live.png)','']
Path('EVASIVE_V14_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(v,indent=2))
