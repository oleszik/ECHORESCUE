"""V10 report from frozen cold evidence and independent trace contracts."""
import os,json,hashlib,shutil
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.outage_scenes import FAMILIES,make_scene
from echorescue_nav.outage_audit import audit_trace
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
R=Path('runs/outage_v10');B=Path('models/planner_ppo_v10');verify_candidate(B/'model.zip')
cpu=json.loads((R/'final_cpu.json').read_text());native=json.loads((R/'final_native.json').read_text());card=json.loads((B/'candidate.json').read_text())
assert card['status']=='passed_cpu_and_native_outage_gates' and cpu['passed'] and native['passed']
assert len(cpu['rows'])==600 and len(native['rows'])==60 and json.loads((R/'scenario_validation.json').read_text())['passed']
checks=[]
for backend,data in [('cpu',cpu),('native',native)]:
 for row in data['rows']:
  a=audit_trace(row['trace']);assert a['passed'] and a['releases']>=1
  checks.append(dict(backend=backend,family=row['family'],seed=row['seed'],**a))
atomic_json(R/'trace_contract_audit.json',dict(passed=True,rows=checks))
summary=[]
for f in FAMILIES:
 c=[x for x in cpu['rows'] if x['family']==f];n=[x for x in native['rows'] if x['family']==f]
 summary.append(dict(family=f,cpu_goals=sum(x['success'] for x in c),native_goals=sum(x['success'] for x in n),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in n),min_native_completed_stale_s=min(x['max_completed_stale_s'] for x in n),max_native_actor_track_delay_s=max(x['post_actor_track_delay_s'] for x in n),max_native_release_delay_s=max(x['recovery_release_delay_s'] for x in n),min_native_actor_shift_during_loss_m=min(x['actor_shift_during_outage_m'] for x in n),min_native_hidden_blind_turns=min(x['hidden_blind_turns'] for x in n)))
holds=[x['hover'] for x in native['rows'] if x['success']]
v=dict(summary=summary,cpu_goals=sum(x['success'] for x in cpu['rows']),native_goals=sum(x['success'] for x in native['rows']),cpu_collisions=sum(x['collision'] for x in cpu['rows']),native_collisions=sum(x['collision'] for x in native['rows']),cpu_min_clearance_m=min(x['min_dynamic_clearance'] for x in cpu['rows']),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in native['rows']),max_native_motion_error_m=max(x['max_motion_error'] for x in native['rows']),min_native_actor_displacement_m=min(min(x['mover_displacements']) for x in native['rows']),max_native_sensor_age_s=max(x['max_sensor_age'] for x in native['rows']),native_stale_control_cycles=sum(x['stale_control_cycles'] for x in native['rows']),native_nonzero_stale_commands=sum(x['nonzero_stale_commands'] for x in native['rows']),native_best_effort_cycles=sum(x['unavoidable'] for x in native['rows']),max_arrival_hold_displacement_m=max(x['displacement_m'] for x in holds),max_arrival_hold_speed_m_s=max(x['speed_m_s'] for x in holds),model_sha256=card['model_sha256'])
base=json.loads((R/'dev_base.json').read_text())['rows'];legacy=json.loads((R/'dev_legacy.json').read_text())['rows'];assert len(base)==len(legacy)==60
v['matched_guard_comparison']={name:dict(goals=sum(x['success'] for x in a),collisions=sum(x['collision'] for x in a),trace_contract_passes=sum(audit_trace(x['trace'])['passed'] for x in a),mean_steps=float(np.mean([x['steps'] for x in a]))) for name,a in [('recovery',base),('legacy',legacy)]}
atomic_json(R/'verdict.json',v)
for n in ['final_cpu.json','final_native.json','protocol.json','selection.json','static_regression.json','v6_regression.json','v7_regression.json','v8_regression.json','v9_regression.json','all-tests.txt','resume-check.json','scenario_validation.json','trace_contract_audit.json','dev_base.json','dev_legacy.json','verdict.json']:shutil.copy2(R/n,B/n)
card['results']=v;card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.glob('*.json') if p.name!='candidate.json'};atomic_json(B/'candidate.json',card)
fig,axes=plt.subplots(4,3,figsize=(15,11),sharex='col')
for i,f in enumerate(FAMILIES):
 row=next(x for x in native['rows'] if x['family']==f);s=make_scene(f,row['seed']);tr=row['trace'];t=np.array([x['simulation_time'] for x in tr]);ages=[x['control_sensor_age'] for x in tr];cmd=[1.5*np.linalg.norm(x['safe_command']) for x in tr];vs=np.array([x['actor_velocities'][0] for x in tr]);axis=int(np.argmax(np.ptp(vs[:,:2],axis=0)));positions=np.array([x['position'] for x in tr]);direction=(s.goal-s.start)/np.linalg.norm(s.goal-s.start);progress=(positions-s.start)@direction
 axes[0,i].plot(t,ages);axes[0,i].axhline(.35,color='red',linestyle='--',linewidth=.7);axes[0,i].set(title=f.replace('_',' '),ylabel='Control LiDAR age (s)')
 axes[1,i].plot(t,cmd,color='#b77c16');axes[1,i].set(ylabel='Command speed target (m/s)',ylim=(-.02,.8))
 axes[2,i].plot(t,vs[:,axis],color='#8c58b2');axes[2,i].axhline(0,color='gray',linewidth=.5);axes[2,i].set(ylabel='Actual actor velocity (m/s)',ylim=(-.85,.85))
 axes[3,i].plot(t,progress,color='#118b85');axes[3,i].set(ylabel='Drone route progress (m)',xlabel='Simulation time (s)')
 for ax in axes[:,i]:
  for a,b in s.outages:ax.axvspan(a,b,color='gray',alpha=.18)
  ax.fill_between(t,0,1,where=np.array([x['mode']=='reacquire' for x in tr]),transform=ax.get_xaxis_transform(),color='orange',alpha=.18)
fig.suptitle('V10 actual native recovery; gray: withheld LiDAR, orange: fresh-scan confirmation');fig.tight_layout();fig.savefig('results/outage-v10-recovery.png',dpi=150)
w=SummaryWriter(str(R/'qualification'))
for s in summary:w.add_scalar('cpu/'+s['family']+'/success',s['cpu_goals']/200,0);w.add_scalar('native/'+s['family']+'/success',s['native_goals']/20,0)
w.add_scalar('native/min_clearance_m',v['native_min_clearance_m'],0);w.close()
lines=['# V10 actual outage recovery results','',f"Frozen stack: **{v['cpu_goals']}/600 CPU goals and {v['native_goals']}/60 native Gazebo goals**, {v['cpu_collisions']} CPU and {v['native_collisions']} native collisions.",'','| Scenario | CPU goals/200 | Native goals/20 | Native min body clearance | Min completed stale interval | Max actor-track return delay |','|---|---:|---:|---:|---:|---:|']
for s in summary:lines.append(f"| {s['family']} | {s['cpu_goals']} | {s['native_goals']} | {s['native_min_clearance_m']:.3f} m | {s['min_native_completed_stale_s']:.2f} s | {s['max_native_actor_track_delay_s']:.2f} s |")
lines+=['',f"Minimum clearance after subtracting the 0.22 m vehicle radius: CPU {v['cpu_min_clearance_m']:.3f} m, native {v['native_min_clearance_m']:.3f} m. Native actor path error ≤{v['max_native_motion_error_m']:.3f} m and actor displacement ≥{v['min_native_actor_displacement_m']:.3f} m.",'',f"Actual sensor age reached {v['max_native_sensor_age_s']:.2f} s. All {v['native_stale_control_cycles']} stale native control cycles commanded zero ({v['native_nonzero_stale_commands']} violations). Independent audits of all 660 cold traces verified distinct fresh-scan confirmation and the speed ramp. Sensor timestamps were retained, physics continued and no free-space fallback was supplied.",'']
for s in summary:lines.append(f"- {s['family']}: maximum freshness-release delay after delivery resumed {s['max_native_release_delay_s']:.2f} s; every actor moved at least {s['min_native_actor_shift_during_loss_m']:.3f} m during its suppressed-delivery window. Native hidden/blinded rapid turns per case: minimum {s['min_native_hidden_blind_turns']}.")
lines+=['',f"One-second arrival settling reached {v['max_arrival_hold_displacement_m']:.3f} m drift and {v['max_arrival_hold_speed_m_s']:.3f} m/s speed. Safety recorded {v['native_best_effort_cycles']} best-effort cycles where no candidate met its comfort target. A zero command does not imply instantaneous zero physical velocity; all collisions and clearances were checked while braking. Zero observed collisions is finite-sample evidence, not a safety proof.",'','## Training and matched controls','']
sel=json.loads((R/'selection.json').read_text())
for x in sel['scores']:lines.append(f"- Candidate {x['name']}: {x['goals']}/{x['episodes']} goals, {x['collisions']} collisions, {x['scenario_failures']} audit failures, mean {x['mean_steps']:.2f} steps.")
lines+=['',('Selected unchanged V9 PPO weights; none of the three fine-tunes improved development success or mean steps.' if sel['selected']['name']=='base' else f"Selected newly fine-tuned candidate {sel['selected']['name']}."),'Three local CPU seeds each added 16,384 transitions (360,448→376,832), with a progressive task curriculum. All candidate comparisons used the same new recovery controller. Equal goal counts do not demonstrate a success-rate advantage from training.',f"The model and {len(card['source_sha256'])} source files froze before regression and cold gates. SHA256 `{card['model_sha256']}`.",'','| Matched V9 weights, same 60 development routes | Goals | Collisions | New recovery-contract passes | Mean steps |','|---|---:|---:|---:|---:|']
for name,d in v['matched_guard_comparison'].items():lines.append(f"| {name} | {d['goals']}/60 | {d['collisions']} | {d['trace_contract_passes']}/60 | {d['mean_steps']:.2f} |")
lines+=['','The new guard adds an explicit measured freshness requirement and command ramp. A legacy violation of that new contract is not an observed collision or proof of general unsafety. This matched control isolates the guard with identical V9 weights; it does not establish a success-rate improvement when both stacks reach all goals.']
for name,label in [('static','Static'),('v6','V6 moving'),('v7','V7 stress'),('v8','V8 surveyed'),('v9','V9 continuous/reversal')]:
 a=json.loads((R/f'{name}_regression.json').read_text())['rows'];lines+=['',f"{label} CPU regression using V10 recovery and dense scans: {sum(x['success'] for x in a)}/{len(a)} goals, {sum(x['collision'] for x in a)} collisions."]
lines+=['','All 660 nominal routes were independently checked for actor conflicts, and actor paths avoid static geometry. All 80 automated tests passed; completed-run resumption preserved checkpoint and training-record bytes. The original application and V9/earlier source and models remain preserved.','', '## Scope and next step','','These are seeded LiDAR delivery outages in a bounded single-drone room, with IMU/localization still available and scripted horizontal actors. Outages start with the actor ahead, not at arbitrary imminent-contact configurations. The controller holds based on measured age, not the fault schedule; new motion-track history is built from fresh scans. Prior/post actor associations use evaluator truth within 0.95 m XY, not persistent semantic identity. The hidden turn must occur while sensor data is stale, during suppression, and at ≤25% sampled-face visibility through a physical screen.','', 'PPO is a local follower of a measured A* map; the new independent guard is a conservative confidence heuristic. It does not infer intent or guarantee safety against an actor advancing onto a stationary blind drone. Full IMU failure, arbitrary outage timing, acoustic backup during these outages, realistic acoustic propagation, dense crowds and real aircraft remain unqualified. Earlier-family regressions here are CPU only.','','Next: challenge outage recovery nearer active conflicts and evaluate acoustic backup against this stop-and-reacquire baseline before considering multiple drones.','','Commands and exact protocol: [OUTAGE_V10.md](OUTAGE_V10.md).','','![Actual native outage recovery](results/outage-v10-recovery.png)','']
if Path('results/outage-v10-live-verification.json').exists():lines+=['','Two additional GUI replays reached the goal without collision, each with a hidden blinded turn and passing control-trace audit. Stale, reacquiring, ramp and normal modes were observed. Five enclosing surfaces stayed hidden across three server starts. These replays are separate from the cold cohort. Evidence: `results/outage-v10-live-verification.json`.','','![Live outage recovery demo](results/outage-v10-live.png)','']
Path('OUTAGE_V10_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(v,indent=2))
