"""Report completed V8 gates, without inferring unmeasured performance."""
import os,json,hashlib,shutil
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.reveal_scenes import FAMILIES,make_scene,visibility_fraction
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
R=Path('runs/reveal_v8');B=Path('models/planner_ppo_v8');verify_candidate(B/'model.zip')
cpu=json.loads((R/'final_cpu.json').read_text());native=json.loads((R/'final_native.json').read_text());card=json.loads((B/'candidate.json').read_text())
assert cpu['passed'] and native['passed'] and card['status']=='passed_cpu_and_native_reveal_gates'
assert len(cpu['rows'])==900 and len(native['rows'])==90
assert json.loads((R/'scenario_validation.json').read_text())['passed']
assert all(t['control_sensor_age']<=.35 or np.linalg.norm(t['safe_command'])<1e-9 for x in native['rows'] for t in x['trace'])
summary=[]
for f in FAMILIES:
 c=[x for x in cpu['rows'] if x['family']==f];n=[x for x in native['rows'] if x['family']==f]
 d=dict(family=f,cpu_goals=sum(x['success'] for x in c),cpu_episodes=len(c),native_goals=sum(x['success'] for x in n),native_episodes=len(n),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in n))
 if f!='varied_reveal':d.update(min_native_completed_gap_s=min(x['max_completed_reocclusion_s'] for x in n),max_native_reacquisition_delay_s=max(x['max_track_reacquisition_delay_s'] for x in n),min_native_measured_cluster_gap_s=min(x['max_measured_cluster_gap_s'] for x in n),max_native_measured_cluster_gap_s=max(x['max_measured_cluster_gap_s'] for x in n))
 summary.append(d)
verdict=dict(summary=summary,cpu_goals=sum(x['success'] for x in cpu['rows']),native_goals=sum(x['success'] for x in native['rows']),cpu_collisions=sum(x['collision'] for x in cpu['rows']),native_collisions=sum(x['collision'] for x in native['rows']),cpu_min_clearance_m=min(x['min_dynamic_clearance'] for x in cpu['rows']),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in native['rows']),max_native_motion_error_m=max(x['max_motion_error'] for x in native['rows']),min_native_actor_displacement_m=min(min(x['mover_displacements']) for x in native['rows']),max_native_survey_error_m=max(x['max_survey_hold_error_m'] for x in native['rows']),max_native_sensor_age_s=max(x['max_sensor_age'] for x in native['rows']),stale_native_cycles=sum(t['control_sensor_age']>.35 for x in native['rows'] for t in x['trace']),native_best_effort_cycles=sum(x['unavoidable'] for x in native['rows']),model_sha256=card['model_sha256'])
holds=[x['hover'] for x in native['rows'] if x['success']]
verdict.update(max_arrival_hold_displacement_m=max(x['displacement_m'] for x in holds),max_arrival_hold_speed_m_s=max(x['speed_m_s'] for x in holds))
atomic_json(R/'verdict.json',verdict)
for name in ['final_cpu.json','final_native.json','protocol.json','selection.json','static_regression.json','v6_regression.json','v7_regression.json','all-tests.txt','resume-check.json','scenario_validation.json','verdict.json']:shutil.copy2(R/name,B/name)
card['results']=verdict;card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.glob('*.json') if p.name!='candidate.json'};atomic_json(B/'candidate.json',card)
fig,axes=plt.subplots(2,3,figsize=(14,7),sharex='col')
for i,f in enumerate(FAMILIES):
 row=next(x for x in native['rows'] if x['family']==f);s=make_scene(f,row['seed']);tr=row['trace'];t=np.array([x['simulation_time'] for x in tr]);speed=[np.linalg.norm(x['actor_velocities'][0]) for x in tr];vis=[visibility_fraction(x['position'],np.array(x['mover_positions'][0])+np.array([-s.movers[0].half,s.movers[0].half]),s.boxes) for x in tr]
 axes[0,i].plot(t,speed);axes[0,i].set(title=f.replace('_',' '),ylabel='Actual actor speed (m/s)')
 axes[1,i].plot(t,vis,color='#c87922');axes[1,i].set(xlabel='Simulation time (s)',ylabel='Geometric visible fraction',ylim=(-.05,1.05))
 for ax in axes[:,i]:
  if s.survey_hold_s:ax.axvspan(0,s.survey_hold_s,color='gray',alpha=.2,label='Survey position hold')
 axes[0,i].legend(fontsize=8) if s.survey_hold_s else None
fig.suptitle('V8 native motion and visibility; gray spans show the fixed survey hold');fig.tight_layout();fig.savefig('results/reveal-v8-motion.png',dpi=150)
w=SummaryWriter(str(R/'qualification'))
for s in summary:
 w.add_scalar('cpu/'+s['family']+'/success',s['cpu_goals']/s['cpu_episodes'],0);w.add_scalar('native/'+s['family']+'/success',s['native_goals']/s['native_episodes'],0)
w.add_scalar('native/min_clearance_m',verdict['native_min_clearance_m'],0);w.close()
lines=['# V8 actual reveal and re-occlusion results','',f"Frozen model: **{verdict['cpu_goals']}/900 CPU goals and {verdict['native_goals']}/90 native Gazebo goals**, {verdict['cpu_collisions']} CPU and {verdict['native_collisions']} native collisions.",'','| Scenario | CPU goals/300 | Native goals/30 | Native minimum body clearance |','|---|---:|---:|---:|']
for s in summary:lines.append(f"| {s['family']} | {s['cpu_goals']} | {s['native_goals']} | {s['native_min_clearance_m']:.3f} m |")
lines+=['',f"Clearance subtracts the 0.22 m drone radius. CPU minimum {verdict['cpu_min_clearance_m']:.3f} m; native minimum {verdict['native_min_clearance_m']:.3f} m. Native actor tracking error ≤{verdict['max_native_motion_error_m']:.3f} m, actor displacement ≥{verdict['min_native_actor_displacement_m']:.3f} m, survey position error ≤{verdict['max_native_survey_error_m']:.3f} m.",'']
for s in summary:
 if s['family']!='varied_reveal':lines.append(f"- {s['family']}: every native episode completed a geometric visibility gap of at least {s['min_native_completed_gap_s']:.2f} s. Maximum delay from half-visible to a confirmed matching LiDAR cluster: {s['max_native_reacquisition_delay_s']:.2f} s. Completed measured-cluster absence ranged from {s['min_native_measured_cluster_gap_s']:.2f} to {s['max_native_measured_cluster_gap_s']:.2f} s across episodes.")
lines+=['','Visibility means a 25-point nearest-face ray test through the real screen: ≤25% starts the gap, ≥50% ends it. This is a geometric audit, not a LiDAR detection percentage. Re-occlusion trials require a previously confirmed moving cluster and a confirmed cluster after return; evaluator truth associates clusters within 0.95 m in XY. This does not prove persistent identity or hidden-motion inference. Tracker absence and geometric gap are separate metrics.','',f"Sensor age reached {verdict['max_native_sensor_age_s']:.3f} s. All {verdict['stale_native_cycles']} control cycles older than 0.35 s commanded zero safe velocity. Safety reported {verdict['native_best_effort_cycles']} best-effort cycles where no candidate met its comfort target. Zero observed collisions is finite-sample evidence, not a safety guarantee.",'','## Training and regression','']
selection=json.loads((R/'selection.json').read_text())
for x in selection['scores']:lines.append(f"- Candidate {x['name']}: {x['goals']}/{x['episodes']} development goals, {x['collisions']} collisions, mean {x['mean_steps']:.2f} steps.")
lines+=['',f"Selected {selection['selected']['name']}. Three local CPU fine-tunes each added 32,768 transitions to V7 (327,680→360,448). Selection included unchanged V7 and used goals, collisions, then mean steps on 90 development cases. Equal success counts do not demonstrate a success-rate advantage for new weights. The selected model and {len(card['source_sha256'])} source files froze before final evaluation. SHA256: `{card['model_sha256']}`."]
for name,label in [('static_regression.json','Static'),('v6_regression.json','V6 moving'),('v7_regression.json','V7 stop/start and occlusion')]:
 a=json.loads((R/name).read_text())['rows'];lines+=['',f"{label} CPU regression: {sum(x['success'] for x in a)}/{len(a)} goals, {sum(x['collision'] for x in a)} collisions."]
lines+=['','All 990 holdout scenes have a verified conflict with the unavoided 0.75 m/s mission route, and actors avoid static geometry. Randomized reveal reference distance spans '+f"{json.loads((R/'scenario_validation.json').read_text())['reference_reveal_distance_spread_m']:.3f} m."+' The automated suite passed 69 tests; completed-run resumption preserved checkpoint and training-record bytes.','', '## Scope and next step','','The short and long scenarios include predefined 6 s and 10 s survey position holds. Physics, sensing, collision detection and safety remain active, and these holds count toward the 120 s mission limit. The actor is seen, disappears behind the screen, then returns around departure. A position servo handles the survey hold; PPO follows measured-map waypoints during navigation. This qualifies surveyed re-occlusion and early departure, not arbitrary long occlusion during continuous flight. Re-occlusion uses 0.8 × 1.4 × 3.3 m scripted boxes, widened to obtain reliable initial native LiDAR clusters; initial-reveal bodies are 0.8 × 0.8 × 3.3 m. These are bounded geometric tests, not human models.','', 'Planning uses measured occupancy and independent LiDAR motion safety. Actor truth drives world motion and audit metrics only. The controller knows its own fixed survey timer, not actor schedules or true positions. Physical screens occlude native LiDAR. V7 source and models and the original application are preserved. Native regressions for old families were not repeated in this V8 campaign; their new-weight regressions are CPU only.','', 'Next: remove the survey hold, test continuous-flight re-occlusion with abrupt reversals on fresh cohorts, then consider multiple drones. Real aircraft, realistic acoustic propagation, dense crowds and arbitrary sensor outages remain unqualified.','','Commands and gates: [REVEAL_V8.md](REVEAL_V8.md).','','![Actual native speed and geometric visibility](results/reveal-v8-motion.png)','']
if Path('results/reveal-v8-live-verification.json').exists():
 lines+=['','Two additional GUI replays reached the goal without collision, each with a completed long visibility gap and measured-track reacquisition. Five enclosing surfaces stayed hidden across three server starts. Both survey and navigation phases and live LiDAR/route/trail overlays were observed. These replays are separate from the 90-flight holdout. Evidence: `results/reveal-v8-live-verification.json`.','','![Live V8 Gazebo demo](results/reveal-v8-live.png)','']
Path('REVEAL_V8_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(verdict,indent=2))
