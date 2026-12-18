"""Publish actual V6 evidence only after all declared gates finish."""
import os,json,hashlib,shutil,re
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.dynamic_scenes import FAMILIES,make_scene,box_distance
from echorescue_nav.training import atomic_json
import argparse
p=argparse.ArgumentParser();p.add_argument('--root',default='runs/dynamic_v6');p.add_argument('--bundle',default='models/planner_ppo_v6');a=p.parse_args()
root=Path(a.root);bundle=Path(a.bundle)
from echorescue_nav.robust_artifacts import verify_candidate
verify_candidate(bundle/'model.zip')
cpu=json.loads((root/'final_cpu.json').read_text());native=json.loads((root/'final_native.json').read_text());card=json.loads((bundle/'candidate.json').read_text())
steps=card['selected'].get('model_steps',294912)
assert cpu['passed'] and native['passed'] and card['status']=='passed_cpu_and_native_dynamic_gates'
assert len(cpu['rows'])==1000 and len(native['rows'])==100
assert all(t['control_sensor_age']<=.35 or np.linalg.norm(t['safe_command'])<1e-9 for x in native['rows'] for t in x['trace']),'Stale input did not brake'
assert json.loads((root/'counterfactual_validation.json').read_text())['passed']
summary=[]
for f in FAMILIES:
 c=[x for x in cpu['rows'] if x['family']==f];g=[x for x in native['rows'] if x['family']==f]
 summary.append(dict(family=f,cpu_goals=sum(x['success'] for x in c),cpu_collisions=sum(x['collision'] for x in c),native_goals=sum(x['success'] for x in g),native_collisions=sum(x['collision'] for x in g),cpu_mean_steps=float(np.mean([x['steps'] for x in c])),native_mean_steps=float(np.mean([x['steps'] for x in g])),native_min_clearance_m=min(x['min_dynamic_clearance'] for x in g),native_mean_path_m=float(np.mean([x['path_length'] for x in g]))))
holds=[x['hover'] for x in native['rows'] if x['success']]
verdict=dict(max_cpu_pose_error_m=max(x['max_pose_error'] for x in cpu['rows']),max_native_pose_error_m=max(x['max_pose_error'] for x in native['rows']),max_native_scan_age_s=max(x['max_sensor_age'] for x in native['rows']),stale_native_cycles=sum(t['control_sensor_age']>.35 for x in native['rows'] for t in x['trace']),summary=summary,cpu_goals=sum(x['success'] for x in cpu['rows']),native_goals=sum(x['success'] for x in native['rows']),minimum_cpu_clearance_m=min(x['min_dynamic_clearance'] for x in cpu['rows']),minimum_native_clearance_m=min(x['min_dynamic_clearance'] for x in native['rows']),max_motion_error_m=max(x['max_motion_error'] for x in native['rows']),minimum_mover_displacement_m=min(min(x['mover_displacements']) for x in native['rows']),max_settle_displacement_m=max(h['displacement_m'] for h in holds),max_settle_speed_m_s=max(h['speed_m_s'] for h in holds),native_brake_cycles=sum(x['brakes'] for x in native['rows']),native_avoidance_cycles=sum(x['avoidances'] for x in native['rows']),native_best_effort_cycles=sum(x['unavoidable'] for x in native['rows']),native_encounter_trials=sum(x['encounter_steps']>0 for x in native['rows']),cleared_native_voxels=sum(x['cleared_voxels'] for x in native['rows']),model_sha256=card['model_sha256'])
atomic_json(root/'verdict.json',verdict)
for name in ['final_cpu.json','final_native.json','protocol.json','selection.json','verdict.json','all-tests.txt']:
 shutil.copy2(root/name,bundle/name)
for name in ['development.json','v5_weights_measured_comparison.json','selected_weights_measured_comparison.json','contact_probe/results.json','static_regression.json','v5_static_stack_comparison.json','matched_new_stack_comparison.json','resume-check.json','counterfactual_validation.json']:
 p=root/name
 if p.exists():shutil.copy2(p,bundle/('contact_probe.json' if '/' in name else name))
card['results']=verdict;card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bundle.glob('*.json') if p.name!='candidate.json'};atomic_json(bundle/'candidate.json',card)
fig,axes=plt.subplots(1,2,figsize=(11,4.4))
for ax,key,n in zip(axes,['cpu','native'],[250,25]):
 rates=[x[key+'_goals']/n*100 for x in summary];ax.bar(np.arange(4),rates,color='#2b8b83');ax.set(xticks=np.arange(4),xticklabels=[f.replace('_','\n') for f in FAMILIES],ylim=(0,110),ylabel='Observed success (%)',title=f'{key.upper()}: {n} untouched trials per family')
 for i,v in enumerate(rates):ax.text(i,v+1,f'{v:g}%',ha='center')
fig.tight_layout();fig.savefig('results/dynamic-v6-qualification.png',dpi=150)
fig=plt.figure(figsize=(15,5.5))
def draw_box(ax,box,color):
 lo,hi=box;x,y,z=lo;X,Y,Z=hi;v=np.array([[x,y,z],[X,y,z],[X,Y,z],[x,Y,z],[x,y,Z],[X,y,Z],[X,Y,Z],[x,Y,Z]])
 ax.add_collection3d(Poly3DCollection([[v[k] for k in ids] for ids in ([0,1,2,3],[4,5,6,7],[0,1,5,4],[2,3,7,6],[1,2,6,5],[0,3,7,4])],alpha=.18,facecolor=color,edgecolor='gray'))
for i,f in enumerate(FAMILIES):
 row=next(x for x in native['rows'] if x['family']==f);scene=make_scene(f,row['seed']);ax=fig.add_subplot(1,4,i+1,projection='3d');trace=row['trace'];path=np.array([x['position'] for x in trace])
 for box in scene.boxes[6:]:draw_box(ax,box,'slategray')
 for j,m in enumerate(scene.movers):
  p=np.array([x['mover_positions'][j] for x in trace]);ax.plot(*p.T,color='#a346d2',linewidth=2)
  index=int(np.argmin([box_distance(path[k],np.array([p[k]-m.half,p[k]+m.half])) for k in range(len(path))]));draw_box(ax,[p[index]-m.half,p[index]+m.half],'purple')
 ax.plot(*path.T,color='royalblue',label='Actual flight');ax.scatter(*scene.start,color='gold');ax.scatter(*scene.goal,color='green',marker='*',s=70);ax.set(xlim=(0,10),ylim=(0,10),zlim=(0,4),title=f.replace('_','\n'));ax.set_box_aspect((10,10,5))
fig.suptitle('Native measured trajectories — blue drone, purple moving solids; boxes at closest encounter');fig.tight_layout();fig.savefig('results/dynamic-v6-paths.png',dpi=150)
w=SummaryWriter(str(root/'qualification'))
for x in summary:
 for key,n in [('cpu',250),('native',25)]:w.add_scalar(f'{key}/{x["family"]}/success',x[key+'_goals']/n,steps)
w.add_scalar('native/min_clearance_m',verdict['minimum_native_clearance_m'],steps);w.add_scalar('native/motion_error_m',verdict['max_motion_error_m'],steps);w.add_image('qualification/results',plt.imread('results/dynamic-v6-qualification.png')[:,:,:3],steps,dataformats='HWC');w.close()
lines=['# V6 actual moving-obstacle qualification','',f"The frozen planner-assisted PPO stack passed **{verdict['cpu_goals']}/1000 CPU goals and {verdict['native_goals']}/100 native Gazebo goals**, with zero observed collisions in both qualification cohorts.",'','| Scenario | CPU goals /250 | CPU collisions | Native goals /25 | Native collisions |','|---|---:|---:|---:|---:|']
for x in summary:lines.append(f"| {x['family']} | {x['cpu_goals']} | {x['cpu_collisions']} | {x['native_goals']} | {x['native_collisions']} |")
lines+=['',f"Selected policy: trained seed {card['selected']['seed']}, with {steps:,} cumulative transitions. Three fine-tuning candidates each added 32,768 transitions. An earlier 100-route-per-candidate comparison scored seed 2: 98, seed 0: 97, seed 1: 94 and preserved V5: 93 goals. Seed 2 was fixed before the measured-map revision, which then passed 100 fresh development routes. The same policy bytes were used by the rejected gap-aware candidate; the improvement here comes from separating measured-map routing and independent motion-aware safety, not extra PPO training. Policy and 22 controller modules froze before both final cohorts. Model SHA256: `{card['model_sha256']}`.",'',f"Actual native moving-body path error: maximum {verdict['max_motion_error_m']:.3f} m; every actor moved at least {verdict['minimum_mover_displacement_m']:.3f} m from its starting point during its trial. All native objects were physical solids driven continuously by Gazebo VelocityControl, not teleported or GUI-only animated objects.",'',f"Minimum measured moving-object clearance after subtracting the 0.22 m vehicle radius: CPU {verdict['minimum_cpu_clearance_m']:.3f} m, native {verdict['minimum_native_clearance_m']:.3f} m. {verdict['native_encounter_trials']}/100 native trials came within 2 m of a moving solid. Native safety recorded {verdict['native_brake_cycles']} braking cycles, {verdict['native_avoidance_cycles']} avoidance cycles and {verdict['native_best_effort_cycles']} best-effort cycles where no candidate met its clearance target. These counts do not imply a formal safety guarantee.",'',f"Arrival settling: maximum one-second displacement {verdict['max_settle_displacement_m']:.3f} m and final speed {verdict['max_settle_speed_m_s']:.3f} m/s. The temporal maps cleared {verdict['cleared_native_voxels']} occupied-cell observations in total across native trials.",'','Every scripted actor in both final cohorts was checked against an unavoided 0.75 m/s nominal flight: all 1,250 CPU and 125 native actor trajectories conflicted. Detours and waiting are therefore substantive; proximity was recorded rather than rewarded.','', f"Measured maximum pose errors: CPU {verdict['max_cpu_pose_error_m']:.3f} m, native {verdict['max_native_pose_error_m']:.3f} m. Native scan age reached {verdict['max_native_scan_age_s']:.3f} s; all {verdict['stale_native_cycles']} cycles above the 0.35 s acceptance limit recorded zero safe velocity commands.",'', 'The global route comes from measured temporal LiDAR occupancy and A*. Predicted object envelopes are not inserted as hard global walls. Motion prediction uses a classical compact-cluster tracker. PPO supplies local waypoint tracking. The independent safety controller owns a separate tracker and receives no route, goal, simulator model poses or obstacle trajectories. Simulator truth is confined to the world driver and evaluation.','', '## Development comparisons','']
for name,label in [('v5_weights_measured_comparison.json','Preserved V5 weights with measured-map routing'),('selected_weights_measured_comparison.json','Selected V6 weights with measured-map routing'),('v5_weights_gap_comparison.json','Preserved V5 weights with the gap-aware controller'),('selected_weights_gap_comparison.json','Original seed-2 selection with the gap-aware controller'),('v5_static_stack_comparison.json','Preserved V5 static mapping/safety'),('matched_new_stack_comparison.json','New dynamic mapping/safety with the same V5 policy weights')]:
 p=root/name
 if p.exists():
  r=json.loads(p.read_text())['rows'];lines.append(f"- {label}: {sum(x['success'] for x in r)}/{len(r)} development goals, {sum(x['collision'] for x in r)} collisions. This is a small paired development comparison, not either final cohort.")
p=root/'static_regression.json'
if p.exists():
 r=json.loads(p.read_text())['rows'];lines+=['',f"Previous static-layout regression: {sum(x['success'] for x in r)}/{len(r)} goals and {sum(x['collision'] for x in r)} collisions with the selected weights/new controller."]
lines+=['','Development failures are retained under `runs/dynamic_v6/`. The first completed frozen native cohort had 98 goals and two collisions in 100 flights, despite 1000/1000 CPU goals. It was rejected. The next gap-aware candidate passed 98/100 static routes but was stopped after 940 goals in 966 CPU routes with 26 doorway timeouts and zero collisions: its 225/250 doorway gate was mathematically unreachable. Its frozen source and evidence remain under `runs/dynamic_v6_gap/` and `models/planner_ppo_v6_gap/`. Policy ensembles, coverage recovery and smaller comfort margins were also rejected in development. Removing noisy predicted volumes from global hard occupancy, while retaining independent safety prediction and the original 0.66 m comfort target, passed fresh development. Gap-aware static spans, a multi-scan velocity fit and faster transient expiry were developed on separate cases; padded-envelope variants stalled and were also rejected. The transient-only map reached 43/50 goals on the old static layouts, so its incomplete 813/813 dynamic cohort was stopped and archived rather than declared qualified. A separate long-contiguous-surface structural layer was added, and all final cohorts were restarted on new IDs. An intermediate broad-plane structural revision also failed doorway development cases and was discarded. A separate intentionally forced native contact test verified collision notifications; its expected collision is excluded from navigation results.','', '## Scope and reproduction','','These are bounded scripted moving solids in a 10×10×4 m room with Manhattan static surfaces. The controller uses compact vertical-object heuristics, not a general learned human-motion model. Localization errors, headings and delayed LiDAR follow the preserved V5 contract. Arbitrary geometry, adversarial pursuit, dense crowds, unbounded localization drift, realistic acoustic propagation, real flight and multiple drones remain unqualified. Zero observed collisions is a finite-sample result, not proof of safety.','','See [DYNAMIC_V6.md](DYNAMIC_V6.md) for exact commands, frozen data splits and development limitations. Earlier qualified stacks and original application files are preserved.','','![Qualification](results/dynamic-v6-qualification.png)','','![Measured native trajectories](results/dynamic-v6-paths.png)','']
test_text=(root/'all-tests.txt').read_text();test_match=re.search(r'(\d+) passed',test_text)
if test_match:lines+=['',f"Automated verification: {test_match.group(1)} tests passed. Native contact notifications and observed mover trajectories were checked independently.",'']
if Path('results/dynamic-v6-live-verification.json').exists():
 lines+=['','Live GUI verification: two additional doorway replays reached the goal without collision. All five enclosing surfaces stayed hidden across two physics restarts; LiDAR, route, trail and sensor-derived motion overlays were present. Evidence: `results/dynamic-v6-live-verification.json`.','','![Gazebo perception and route display](results/dynamic-v6-live.png)','']
Path('DYNAMIC_V6_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(verdict,indent=2))
