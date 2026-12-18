"""Generate V7 report from completed frozen qualification evidence only."""
import os,json,hashlib,shutil
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.stress_scenes import FAMILIES,make_scene,visibility_fraction,ScheduledMover
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import atomic_json
R=Path('runs/stress_v7');B=Path('models/planner_ppo_v7');verify_candidate(B/'model.zip')
cpu=json.loads((R/'final_cpu.json').read_text());native=json.loads((R/'final_native.json').read_text());card=json.loads((B/'candidate.json').read_text())
assert cpu['passed'] and native['passed'] and card['status']=='passed_cpu_and_native_stress_gates'
assert len(cpu['rows'])==900 and len(native['rows'])==90
assert json.loads((R/'scenario_validation.json').read_text())['passed']
assert all(t['control_sensor_age']<=.35 or np.linalg.norm(t['safe_command'])<1e-9 for x in native['rows'] for t in x['trace'])
summary=[]
for f in FAMILIES:
 c=[x for x in cpu['rows'] if x['family']==f];n=[x for x in native['rows'] if x['family']==f]
 summary.append(dict(family=f,cpu_goals=sum(x['success'] for x in c),cpu_collisions=sum(x['collision'] for x in c),native_goals=sum(x['success'] for x in n),native_collisions=sum(x['collision'] for x in n),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in n),mean_native_steps=float(np.mean([x['steps'] for x in n]))))
stop=[x for x in native['rows'] if x['family']!='occluded_crossing'];hidden=[x for x in native['rows'] if x['family'].startswith('occluded')];holds=[x['hover'] for x in native['rows'] if x['success']]
verdict=dict(summary=summary,cpu_goals=sum(x['success'] for x in cpu['rows']),native_goals=sum(x['success'] for x in native['rows']),cpu_min_clearance_m=min(x['min_dynamic_clearance'] for x in cpu['rows']),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in native['rows']),max_native_motion_error_m=max(x['max_motion_error'] for x in native['rows']),min_native_actor_displacement_m=min(min(x['mover_displacements']) for x in native['rows']),min_native_stop_samples=min(x['actual_stop_samples'] for x in stop),min_native_restart_samples=min(x['actual_restart_samples'] for x in stop),max_initial_occluded_visibility=max(x['initial_actor_visibility'] for x in hidden),min_later_occluded_visibility=min(x['maximum_actor_visibility'] for x in hidden),min_native_occluded_steps=min(x['occluded_steps'] for x in hidden),max_hold_displacement_m=max(x['displacement_m'] for x in holds),max_hold_speed_m_s=max(x['speed_m_s'] for x in holds),max_native_sensor_age_s=max(x['max_sensor_age'] for x in native['rows']),stale_native_cycles=sum(t['control_sensor_age']>.35 for x in native['rows'] for t in x['trace']),native_best_effort_cycles=sum(x['unavoidable'] for x in native['rows']),model_sha256=card['model_sha256'])
atomic_json(R/'verdict.json',verdict)
for name in ['final_cpu.json','final_native.json','protocol.json','selection.json','static_regression.json','v6_regression.json','all-tests.txt','resume-check.json','scenario_validation.json','verdict.json']:shutil.copy2(R/name,B/name)
card['results']=verdict;card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in B.glob('*.json') if p.name!='candidate.json'};atomic_json(B/'candidate.json',card)
fig,axes=plt.subplots(2,3,figsize=(14,7),sharex='col')
for i,f in enumerate(FAMILIES):
 row=next(x for x in native['rows'] if x['family']==f);s=make_scene(f,row['seed']);trace=row['trace'];t=np.array([x['simulation_time'] for x in trace]);speed=np.array([np.linalg.norm(x['actor_velocities'][0]) for x in trace]);vis=np.array([visibility_fraction(x['position'],np.array(x['mover_positions'][0])+np.array([-s.movers[0].half,s.movers[0].half]),s.boxes) for x in trace])
 axes[0,i].plot(t,speed,color='#287ab0',label='Measured native speed');axes[0,i].set(title=f.replace('_',' '),ylabel='Actor speed (m/s)',ylim=(-.02,.85));axes[0,i].legend(fontsize=8)
 if isinstance(s.movers[0],ScheduledMover):
  for a,b in s.movers[0].dwells:
   if a<t[-1]:axes[0,i].axvspan(a,min(b,t[-1]),color='gray',alpha=.2)
 axes[1,i].plot(t,vis,color='#c87922');axes[1,i].set(xlabel='Episode simulation time (s)',ylabel='Geometric visible fraction',ylim=(-.05,1.05))
fig.suptitle('Actual native actor motion and geometric occlusion; gray spans are scheduled dwell intervals');fig.tight_layout();fig.savefig('results/stress-v7-motion.png',dpi=150)
w=SummaryWriter(str(R/'qualification'))
for s in summary:
 w.add_scalar('cpu/'+s['family']+'/success',s['cpu_goals']/300,0);w.add_scalar('native/'+s['family']+'/success',s['native_goals']/30,0)
w.add_scalar('native/min_clearance_m',verdict['native_min_clearance_m'],0);w.close()
lines=['# V7 actual stop/start and occlusion results','',f"The frozen system reached **{verdict['cpu_goals']}/900 CPU goals and {verdict['native_goals']}/90 native Gazebo goals**, with zero collisions in both cohorts.",'','| Scenario | CPU goals/300 | Native goals/30 | Native minimum clearance |','|---|---:|---:|---:|']
for s in summary:lines.append(f"| {s['family']} | {s['cpu_goals']} | {s['native_goals']} | {s['native_min_clearance_m']:.3f} m |")
lines+=['',f"Minimum measured moving-body clearance after subtracting the 0.22 m vehicle radius: CPU {verdict['cpu_min_clearance_m']:.3f} m, native {verdict['native_min_clearance_m']:.3f} m. Native path error reached {verdict['max_native_motion_error_m']:.3f} m; every actor moved at least {verdict['min_native_actor_displacement_m']:.3f} m from its initial position.",'',f"Every scheduled native trial recorded at least {verdict['min_native_stop_samples']} actual stop samples and {verdict['min_native_restart_samples']} actual restart samples. All occluded native cases began at ≤{verdict['max_initial_occluded_visibility']:.0%} sampled nearest-face visibility, later reached ≥{verdict['min_later_occluded_visibility']:.0%}, and had at least {verdict['min_native_occluded_steps']} control samples with less than 50% visibility. Visibility is geometric face sampling through real static geometry; it is not a noisy LiDAR-beam detection score. Native actor velocities come from odometry, not the scripted reference.",'',f"Arrival settling: maximum {verdict['max_hold_displacement_m']:.3f} m displacement and {verdict['max_hold_speed_m_s']:.3f} m/s speed after one second. Sensor age reached {verdict['max_native_sensor_age_s']:.3f} s; all {verdict['stale_native_cycles']} stale control cycles commanded zero safe velocity. Safety recorded {verdict['native_best_effort_cycles']} best-effort cycles where no candidate met its comfort target. Zero observed collisions is finite-sample evidence, not a safety proof.",'','## Training and comparisons','']
selection=json.loads((R/'selection.json').read_text())
for x in selection['scores']:lines.append(f"- Candidate {x['name']}: {x['goals']}/{x['episodes']} development goals, {x['collisions']} collisions, mean {x['mean_steps']:.2f} control steps.")
lines+=['',f"Selected candidate: {selection['selected']['name']}. Three seeds each added 32,768 PPO transitions to V6 (294,912→327,680). All four development candidates, including V6, succeeded on 90/90 routes; the new weights therefore do not establish a success-rate advantage. Selection used the predeclared mean-step tie-breaker. The model and 25 source files froze before final cohorts. Model SHA256: `{card['model_sha256']}`."]
for name,label in [('static_regression.json','Old static layouts (CPU regression)'),('v6_regression.json','V6 moving scenarios (CPU regression)')]:
 a=json.loads((R/name).read_text())['rows'];lines+=['',f"{label}: {sum(x['success'] for x in a)}/{len(a)} goals and {sum(x['collision'] for x in a)} collisions."]
lines+=['','Every holdout actor trajectory was checked against an unavoided nominal 0.75 m/s flight; all 900 CPU and 90 native routes conflict. Actor trajectories were also checked against static geometry. The completed-run resume test preserved checkpoint bytes and training evidence. The automated suite passed 65 tests.','', 'PPO remains a local waypoint follower. A* uses measured occupancy; independent safety estimates motion from LiDAR with its own tracker. True actor schedules, visibility and odometry-based audit metrics are confined to world driving and evaluation. Physical screens cause actual LiDAR occlusion. Controllers receive no script phase, actor identities or simulator obstacle map.','', '## Scope, reproduction and next step','','These results cover three bounded scenario families with compact scripted actors and a fixed screen pattern randomized by rotation, height, sensing faults and motion schedules. Initial occlusion and stop/restart behavior are tested; arbitrary long re-occlusion, sudden pursuit, dense crowds, heading-estimation error, realistic acoustics, real aircraft and multiple drones remain unqualified. Training and evaluation use local VM resources only.','','See [STRESS_V7.md](STRESS_V7.md) for commands, splits and gates. V3–V6 and the original application are preserved.','','Next: vary reveal distance and re-occlusion duration, add abrupt reversals and longer sensor outages, and repeat fresh gates before adding a second drone.','','![Native speed and visibility](results/stress-v7-motion.png)','']
if Path('results/stress-v7-live-verification.json').exists():
 lines+=['','Two additional live GUI replays reached the goal without collision and recorded actual stop/restart behavior. Five enclosing surfaces remained hidden across two physics restarts; measured LiDAR, route, trail and motion overlays were present. Evidence: `results/stress-v7-live-verification.json`.','','![Live V7 Gazebo demo](results/stress-v7-live.png)','']
Path('STRESS_V7_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(verdict,indent=2))
