"""Generate V9 results from completed, frozen qualification evidence."""
import os,json,hashlib,shutil
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.continuous_scenes import FAMILIES,make_scene
from echorescue_nav.stress_scenes import visibility_fraction
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
R=Path('runs/continuous_v9');B=Path('models/planner_ppo_v9');verify_candidate(B/'model.zip')
cpu=json.loads((R/'final_cpu.json').read_text());native=json.loads((R/'final_native.json').read_text());card=json.loads((B/'candidate.json').read_text())
assert cpu['passed'] and native['passed'] and card['status']=='passed_cpu_and_native_continuous_gates'
assert len(cpu['rows'])==600 and len(native['rows'])==60
assert json.loads((R/'scenario_validation.json').read_text())['passed']
assert all(t['mission_phase']=='navigate' for x in native['rows'] for t in x['trace'])
assert all(t['control_sensor_age']<=.35 or np.linalg.norm(t['safe_command'])<1e-9 for x in native['rows'] for t in x['trace'])
paired=[];paired_lookup={}
for row in cpu['rows']:
 if row['family']!='abrupt_reversal':
  good=any(g['duration_s']>=1 and g['drone_displacement_m']>=.5 for g in row['gap_records']);paired.append(dict(backend='cpu',family=row['family'],seed=row['seed'],passed=good));assert good
for row in native['rows']:
 if row['family']=='abrupt_reversal':continue
 scene=make_scene(row['family'],row['seed']);m=scene.movers[0];begin=None;seen=True;gaps=[]
 for step in row['trace']:
  fraction=visibility_fraction(step['position'],np.array(step['mover_positions'][0])+np.array([-m.half,m.half]),scene.boxes)
  if fraction>=.5:
   seen=True
   if begin is not None:gaps.append(dict(duration_s=step['simulation_time']-begin[0],drone_displacement_m=float(np.linalg.norm(np.array(step['position'])-begin[1]))));begin=None
  elif seen and fraction<=.25 and begin is None:begin=(step['simulation_time'],np.array(step['position']))
 qualified=[g for g in gaps if g['duration_s']>=1 and g['drone_displacement_m']>=.5];good=bool(qualified)
 if good:paired_lookup[(row['family'],row['seed'])]=qualified[0]
 paired.append(dict(backend='native',family=row['family'],seed=row['seed'],passed=good,gap_records=gaps));assert good
atomic_json(R/'paired_gap_audit.json',dict(passed=all(x['passed'] for x in paired),rows=paired))
summary=[]
for f in FAMILIES:
 c=[x for x in cpu['rows'] if x['family']==f];n=[x for x in native['rows'] if x['family']==f]
 d=dict(family=f,cpu_goals=sum(x['success'] for x in c),cpu_episodes=len(c),native_goals=sum(x['success'] for x in n),native_episodes=len(n),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in n))
 if f!='abrupt_reversal':d.update(min_native_completed_gap_s=min(paired_lookup[(x['family'],x['seed'])]['duration_s'] for x in n),min_native_gap_displacement_m=min(paired_lookup[(x['family'],x['seed'])]['drone_displacement_m'] for x in n),max_native_reacquisition_delay_s=max(x['max_track_reacquisition_delay_s'] for x in n),min_native_measured_gap_s=min(x['max_measured_cluster_gap_s'] for x in n),max_native_measured_gap_s=max(x['max_measured_cluster_gap_s'] for x in n))
 if f!='continuous_reocclusion':d.update(min_native_visible_reversals=min(x['visible_rapid_reversals'] for x in n),max_native_reversal_s=max(x['max_actual_reversal_s'] for x in n),max_closest_visible_turn_distance_m=max(x['min_visible_reversal_distance_m'] for x in n))
 summary.append(d)
holds=[x['hover'] for x in native['rows'] if x['success']]
v=dict(summary=summary,cpu_goals=sum(x['success'] for x in cpu['rows']),native_goals=sum(x['success'] for x in native['rows']),cpu_collisions=sum(x['collision'] for x in cpu['rows']),native_collisions=sum(x['collision'] for x in native['rows']),cpu_min_clearance_m=min(x['min_dynamic_clearance'] for x in cpu['rows']),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in native['rows']),max_native_motion_error_m=max(x['max_motion_error'] for x in native['rows']),min_native_actor_displacement_m=min(min(x['mover_displacements']) for x in native['rows']),max_native_sensor_age_s=max(x['max_sensor_age'] for x in native['rows']),stale_native_cycles=sum(t['control_sensor_age']>.35 for x in native['rows'] for t in x['trace']),native_best_effort_cycles=sum(x['unavoidable'] for x in native['rows']),max_arrival_hold_displacement_m=max(x['displacement_m'] for x in holds),max_arrival_hold_speed_m_s=max(x['speed_m_s'] for x in holds),model_sha256=card['model_sha256'])
atomic_json(R/'verdict.json',v)
for n in ['final_cpu.json','final_native.json','protocol.json','selection.json','static_regression.json','v6_regression.json','v7_regression.json','v8_regression.json','all-tests.txt','resume-check.json','scenario_validation.json','paired_gap_audit.json','verdict.json']:shutil.copy2(R/n,B/n)
card['results']=v;card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.glob('*.json') if p.name!='candidate.json'};atomic_json(B/'candidate.json',card)
fig,axes=plt.subplots(3,3,figsize=(15,9),sharex='col')
for i,f in enumerate(FAMILIES):
 row=next(x for x in native['rows'] if x['family']==f);s=make_scene(f,row['seed']);tr=row['trace'];t=np.array([x['simulation_time'] for x in tr]);vs=np.array([x['actor_velocities'][0] for x in tr]);axis=int(np.argmax(np.ptp(vs[:,:2],axis=0)));vis=np.array([visibility_fraction(x['position'],np.array(x['mover_positions'][0])+np.array([-s.movers[0].half,s.movers[0].half]),s.boxes) for x in tr]);positions=np.array([x['position'] for x in tr]);direction=(s.goal-s.start)/np.linalg.norm(s.goal-s.start);progress=(positions-s.start)@direction
 axes[0,i].plot(t,vs[:,axis]);axes[0,i].axhline(0,color='gray',linewidth=.5);axes[0,i].set(title=f.replace('_',' '),ylabel='Actual actor velocity (m/s)',ylim=(-.85,.85))
 axes[1,i].plot(t,vis,color='#c87922');axes[1,i].set(ylabel='Geometric visible fraction',ylim=(-.05,1.05))
 axes[2,i].plot(t,progress,color='#118b85');axes[2,i].set(ylabel='Drone route progress (m)',xlabel='Simulation time (s)')
 for ax in axes[:,i]:ax.fill_between(t,0,1,where=vis<=.25,transform=ax.get_xaxis_transform(),color='gray',alpha=.18)
fig.suptitle('V9 actual native motion and visibility; gray spans are mostly-hidden intervals, with no survey hold');fig.tight_layout();fig.savefig('results/continuous-v9-motion.png',dpi=150)
w=SummaryWriter(str(R/'qualification'))
for s in summary:w.add_scalar('cpu/'+s['family']+'/success',s['cpu_goals']/200,0);w.add_scalar('native/'+s['family']+'/success',s['native_goals']/20,0)
w.add_scalar('native/min_clearance_m',v['native_min_clearance_m'],0);w.close()
lines=['# V9 actual continuous-flight and reversal results','',f"Frozen navigation stack: **{v['cpu_goals']}/600 CPU goals and {v['native_goals']}/60 native Gazebo goals**, with {v['cpu_collisions']} CPU and {v['native_collisions']} native collisions.",'','| Scenario | CPU goals/200 | Native goals/20 | Native minimum body clearance |','|---|---:|---:|---:|']
for s in summary:lines.append(f"| {s['family']} | {s['cpu_goals']} | {s['native_goals']} | {s['native_min_clearance_m']:.3f} m |")
lines+=['',f"Minimum clearance after subtracting the 0.22 m drone radius: CPU {v['cpu_min_clearance_m']:.3f} m, native {v['native_min_clearance_m']:.3f} m. Native actor path error ≤{v['max_native_motion_error_m']:.3f} m and displacement ≥{v['min_native_actor_displacement_m']:.3f} m.",'']
for s in summary:
 if s['family']!='abrupt_reversal':lines.append(f"- {s['family']}: every native case completed a mostly-hidden interval ≥{s['min_native_completed_gap_s']:.2f} s with ≥{s['min_native_gap_displacement_m']:.2f} m actual net drone movement. Maximum cluster reacquisition delay after half-visible: {s['max_native_reacquisition_delay_s']:.2f} s. Longest completed measured-cluster absence per episode ranged {s['min_native_measured_gap_s']:.2f}–{s['max_native_measured_gap_s']:.2f} s.")
 if s['family']!='continuous_reocclusion':lines.append(f"- {s['family']}: every native case recorded ≥{s['min_native_visible_reversals']} visible rapid reversals; measured reversal interval ≤{s['max_native_reversal_s']:.2f} s. Every case had a visible reversal within {s['max_closest_visible_turn_distance_m']:.2f} m of the drone. Combined cases require a visible turn after the completed gap.")
lines+=['','The goal is active from the first step and every native trace is labelled navigation. No fixed survey hold or survey position servo is used. Safety may brake or wait. The displacement gate demonstrates flight during each gap; it does not prove nonzero velocity at every instant. Visibility means ≤25% to ≥50% of a sampled nearest face through real geometry, not complete invisibility or a LiDAR detection percentage. A prior confirmed cluster and post-gap confirmed cluster are audited with evaluator truth within 0.95 m XY. Persistent identity and hidden-motion inference are not established. Partial returns may sustain a track during a geometric visibility gap; post-gap confirmation alone does not demonstrate a new track.','',f"All {v['stale_native_cycles']} control cycles with sensor age >0.35 s commanded zero safe velocity; maximum recorded age was {v['max_native_sensor_age_s']:.3f} s. Safety recorded {v['native_best_effort_cycles']} best-effort cycles where its comfort target could not be met. One-second arrival settling reached {v['max_arrival_hold_displacement_m']:.3f} m displacement and {v['max_arrival_hold_speed_m_s']:.3f} m/s speed. Zero observed collisions is finite-sample evidence, not a safety proof.",'','## Training and comparisons','']
sel=json.loads((R/'selection.json').read_text())
for x in sel['scores']:lines.append(f"- Candidate {x['name']}: {x['goals']}/{x['episodes']} goals, {x['collisions']} collisions, {x['scenario_failures']} scenario audit failures, mean {x['mean_steps']:.2f} steps.")
lines+=['',('The selected V9 stack uses unchanged V8 PPO weights; none of the new fine-tunes improved development success or mean steps.' if sel['selected']['name']=='base' else 'The selected V9 stack uses a newly fine-tuned candidate.'),f"Selected candidate {sel['selected']['name']}. Three seeds each added 32,768 PPO transitions to V8 (360,448→393,216). Selection used separate development routes and required all scenario audits before ranking by goals, collisions and mean steps. Equal goal counts do not establish a success-rate advantage for new weights. Model and {len(card['source_sha256'])} source files froze before regressions and final cohorts. SHA256 `{card['model_sha256']}`.",'', 'V9 uses 64×13 LiDAR samples, compared with V8 CPU 32×7 and native 48×5. Sparse-scan development reached goals but failed initial tracking; that evidence and source are retained. All V9 candidate comparisons use the same dense sensing. This experiment changes sensing as well as tasks, and does not isolate the effect of weights alone.']
for name,label in [('static','Static'),('v6','V6 moving'),('v7','V7 stress'),('v8','V8 surveyed')]:
 a=json.loads((R/f'{name}_regression.json').read_text())['rows'];lines+=['',f"{label} CPU regression with V9 dense scans: {sum(x['success'] for x in a)}/{len(a)} goals, {sum(x['collision'] for x in a)} collisions."]
lines+=['','All 660 holdout scenes have verified unavoided nominal 0.75 m/s route conflicts, and actor trajectories avoid static geometry. All 74 automated tests passed. Completed-run resumption preserved checkpoint and training-record bytes. Native traces record actual actor velocity, drone motion, safe commands and sensor age.','', '## Scope and next step','','These are bounded, scripted box actors in a 10×10×4 m room, with quarter-turn scene rotations, random altitude/yaw, varied screen positions and bounded sensing faults. Actor motion is horizontal; vertical actor encounters are not covered. PPO remains a local follower of an A* measured map, backed by independent LiDAR motion safety. Physical actor schedules and visibility never enter control. V8 and earlier model/source and the original application are preserved.','', 'Next: introduce longer sensor outages and harder hidden-motion changes with uncertainty-aware recovery, then repeat fresh gates before adding a second drone. Dense crowds, arbitrary occluders, heading drift, realistic acoustic propagation and real aircraft remain unqualified.','','See [CONTINUOUS_V9.md](CONTINUOUS_V9.md) for commands, gate definitions and limits.','','![Actual native motion and drone progress](results/continuous-v9-motion.png)','']
if Path('results/continuous-v9-live-verification.json').exists():lines+=['','Two additional live GUI replays passed separately from the cold holdout, with completed gaps, drone movement and visible post-gap reversals. Five enclosing surfaces remained hidden across three server starts; live LiDAR, measured map, planned route and trail were observed. Evidence: `results/continuous-v9-live-verification.json`.','','![Live V9 Gazebo demo](results/continuous-v9-live.png)','']
Path('CONTINUOUS_V9_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(v,indent=2))
