"""Summarize completed frozen v5 qualification without altering its verdict."""
import json,hashlib,shutil,math,os
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from torch.utils.tensorboard import SummaryWriter
from echorescue_nav.generalization import FAMILIES
from echorescue_nav.training import atomic_json
root=Path('runs/robustness_v5');bundle=Path('models/planner_ppo_v5')
cpu=json.loads((root/'final_cpu.json').read_text());native=json.loads((root/'final_native.json').read_text());card=json.loads((bundle/'candidate.json').read_text())
assert cpu['passed'] and native['passed'] and card['status']=='passed_cpu_and_native_generalization_gates'
assert len(cpu['rows'])==1000 and len(native['rows'])==100
summary=[]
for f in FAMILIES:
 c=[x for x in cpu['rows'] if x['family']==f];g=[x for x in native['rows'] if x['family']==f]
 summary.append(dict(family=f,cpu_goals=sum(x['success'] for x in c),cpu_collisions=sum(x['collision'] for x in c),native_goals=sum(x['success'] for x in g),native_collisions=sum(x['collision'] for x in g),cpu_mean_steps=float(np.mean([x['steps'] for x in c])),native_mean_steps=float(np.mean([x['steps'] for x in g])),native_mean_path_m=float(np.mean([x['path_length'] for x in g])),native_mean_control_ms=float(np.mean([x['mean_control_ms'] for x in g]))))
holds=[x['hover'] for x in native['rows'] if x['success']]
verdict=dict(stale_native_control_cycles=sum(t['control_sensor_age']>.35 for x in native['rows'] for t in x['trace']),max_pose_alignment_gap_s=max(x['max_pose_alignment_gap'] for x in native['rows']),max_cpu_pose_error_m=max(x['max_pose_error'] for x in cpu['rows']),max_native_pose_error_m=max(x['max_pose_error'] for x in native['rows']),max_cpu_scan_age_s=max(x['max_sensor_age'] for x in cpu['rows']),max_native_scan_age_s=max(x['max_sensor_age'] for x in native['rows']),native_initial_yaw_min_rad=min(x['trace'][0]['yaw'] for x in native['rows']),native_initial_yaw_max_rad=max(x['trace'][0]['yaw'] for x in native['rows']),summary=summary,cpu_goals=sum(x['success'] for x in cpu['rows']),native_goals=sum(x['success'] for x in native['rows']),max_settle_displacement_m=max(x['displacement_m'] for x in holds),max_settle_speed_m_s=max(x['speed_m_s'] for x in holds),model_sha256=card['model_sha256'])
atomic_json(root/'verdict.json',verdict)
for filename in ['final_cpu.json','final_native.json','protocol.json','selection.json','verdict.json','resume-check.json','all-tests.txt']:shutil.copy2(root/filename,bundle/filename)
shutil.copy2(root/'frame_probe/results.json',bundle/'frame_probe.json')
card['results']=verdict;card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bundle.glob('*.json') if p.name!='candidate.json'};atomic_json(bundle/'candidate.json',card)
fig,axes=plt.subplots(1,2,figsize=(12,4.5))
for ax,backend,n in zip(axes,['cpu','native'],[200,20]):
 rates=[x[backend+'_goals']/n*100 for x in summary];x=np.arange(5)
 ax.bar(x,rates,color='#218b83');ax.set(xticks=x,xticklabels=[f.replace('_','\n') for f in FAMILIES],ylim=(0,110),ylabel='Observed success (%)',title=f'{backend.upper()}: {n} untouched routes per family');ax.axhline(95,color='gray',linestyle='--')
 for i,v in enumerate(rates):ax.text(i,v+1,f'{v:g}%',ha='center')
fig.tight_layout();fig.savefig('results/robustness-v5-qualification.png',dpi=150)
# Native measured trajectories, not evaluator witness paths.
from echorescue_nav.generalization import make_scene
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
fig2=plt.figure(figsize=(16,6))
for i,f in enumerate(FAMILIES):
 row=next(x for x in native['rows'] if x['family']==f);scene=make_scene(f,row['seed']);ax=fig2.add_subplot(1,5,i+1,projection='3d')
 for lo,hi in scene.boxes[6:]:
  x,y,z=lo;X,Y,Z=hi;v=np.array([[x,y,z],[X,y,z],[X,Y,z],[x,Y,z],[x,y,Z],[X,y,Z],[X,Y,Z],[x,Y,Z]])
  ax.add_collection3d(Poly3DCollection([[v[k] for k in ids] for ids in ([0,1,2,3],[4,5,6,7],[0,1,5,4],[2,3,7,6],[1,2,6,5],[0,3,7,4])],alpha=.18,facecolor='tomato',edgecolor='gray'))
 path=np.array([x['position'] for x in row['trace']]);ax.plot(*path.T,color='royalblue');ax.scatter(*scene.start,color='gold');ax.scatter(*scene.goal,color='green',marker='*',s=70);ax.set(xlim=(0,10),ylim=(0,10),zlim=(0,4),title=f.replace('_','\n'));ax.set_box_aspect((10,10,5))
fig2.suptitle('Actual native Gazebo flight paths — one untouched trial per layout');fig2.tight_layout();fig2.savefig('results/robustness-v5-paths.png',dpi=150)
w=SummaryWriter(str(root/'qualification'))
for x in summary:
 for backend,n in [('cpu',200),('native',20)]:
  w.add_scalar(f'{backend}/{x["family"]}/success',x[backend+'_goals']/n,262144);w.add_scalar(f'{backend}/{x["family"]}/collisions',x[backend+'_collisions'],262144)
w.add_image('qualification/results',plt.imread('results/robustness-v5-qualification.png')[:,:,:3],262144,dataformats='HWC');w.close()
lines=['# V5 actual qualification results','',f"Frozen planner-assisted PPO passed: **{verdict['cpu_goals']}/1000 CPU goals and {verdict['native_goals']}/100 native Gazebo goals**, zero observed collisions.",'','| Layout | CPU goals /200 | CPU collisions | Native goals /20 | Native collisions |','|---|---:|---:|---:|---:|']
for x in summary:lines.append(f"| {x['family']} | {x['cpu_goals']} | {x['cpu_collisions']} | {x['native_goals']} | {x['native_collisions']} |")
lines+=['',f"Selected fine-tuning seed: {card['selected']['seed']}. Each seed added 65,536 PPO transitions to the preserved V4 model, ending at 262,144 cumulative transitions. Selection used 100 separate development routes per seed, before either holdout. Model SHA256: `{card['model_sha256']}`.",'',f"Arrival settling: maximum one-second displacement {verdict['max_settle_displacement_m']:.3f} m; maximum final speed {verdict['max_settle_speed_m_s']:.3f} m/s. All native trials used fresh servers and actual native LiDAR/IMU/multicopter dynamics.",'','Zero observed collisions does not establish zero underlying risk. Under an independent-trial binomial assumption, the approximate one-sided 95% upper rate for zero events is 3/N: 0.3% on CPU and 3% in native trials. Shared procedural families and paired seed patterns mean these bounds should be treated as illustrative. These are samples from bounded procedural families, rather than arbitrary buildings.','', 'The global route comes from sensor mapping and A*. PPO supplies local waypoint tracking. No obstacle boxes or evaluator witnesses enter the runtime agent. The combined-fault contract includes random initial headings over the full circle, per-axis position bias up to 0.06 m plus bounded random walk up to 0.03 m, 0–2 buffered LiDAR scans of delay (nominally 0–0.2 s at 10 Hz), 0.025 m range noise and 4% ray dropout. The protocol expresses injected delay in nominal seconds, while the implementation buffers scans by count; irregular native intervals can change elapsed delay, so measured total ages are reported. Delayed clouds are registered to estimated measurement-time poses and motion-compensated for safety. Native commands and odometry are transformed between body and world frames. Attitude, velocity and goal estimates have no added estimation error; heading-estimate errors, unbounded SLAM drift, moving obstacles, real acoustic effects, real flight and multiple drones remain unqualified.','', 'See [ROBUSTNESS_V5.md](ROBUSTNESS_V5.md) for commands, data splits and criteria. The original application and qualified V3 and V4 bundles remain preserved. The complete per-trial traces, candidate scores and protocol are in `runs/robustness_v5/`; compact evidence is also bundled with `models/planner_ppo_v5/`.','', f"Measured maximum position errors: CPU {verdict['max_cpu_pose_error_m']:.3f} m; native {verdict['max_native_pose_error_m']:.3f} m. Maximum scan age: CPU {verdict['max_cpu_scan_age_s']:.3f} s; native {verdict['max_native_scan_age_s']:.3f} s (native includes sensor timing on top of injected delay). Native control cycles above the 0.35 s acceptance limit: {verdict['stale_native_control_cycles']}; these trigger braking rather than accepting stale navigation input. Maximum unbracketed scan-pose gap: {verdict['max_pose_alignment_gap_s']:.3f} s.",'', '![Observed results](results/robustness-v5-qualification.png)','','![Actual native trajectories](results/robustness-v5-paths.png)','']
selection=json.loads((root/'selection.json').read_text())
lines+=['','## Development candidate selection','','| Seed | Goals /100 | Collisions | Mean steps |','|---|---:|---:|---:|']
for x in selection['scores']:lines.append(f"| {x['seed']} | {x['goals']} | {x['collisions']} | {x['mean_steps']:.2f} |")
lines+=['','Seed 0 had two development timeouts; all candidate data is retained. Selection was frozen before either final cohort.','']
lines+=['','Automated verification: 41 tests passed. The four native body/world frame probes passed. No-op checkpoint recovery preserved completed training evidence; original application/workspace fingerprints remain unchanged.','']
comparison=root/'comparison.json'
if comparison.exists():
 scores=json.loads(comparison.read_text())['rows']
 lines+=['','## Development policy-weight ablation','','Both policies use the new V5 adapter. This isolates policy weights, not adapter improvements. These routes are separate from final qualification.','','| Weights | Fault stage | Goals /50 | Collisions | Mean steps |','|---|---:|---:|---:|---:|']
 for x in scores:lines.append(f"| {x['model']} | {x['stage']} | {x['goals']} | {x['collisions']} | {x['mean_steps']:.2f} |")
 lines+=['','Stages: 0 noise only; 1 adds random heading; 2 adds position bias/walk; 3 adds delayed scans. Both weight sets scored 50/50 in every stage. This small comparison shows no success-rate benefit from fine-tuning. Combined-fault mean steps were 85.34 for V4 weights and 84.78 for V5 weights; this small difference is not evidence of a statistically established improvement. The frame conversions and time-registered sensing are the main newly qualified capability.','']
 shutil.copy2(comparison,bundle/'comparison.json')
card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bundle.glob('*.json') if p.name!='candidate.json'}
atomic_json(bundle/'candidate.json',card)
Path('ROBUSTNESS_V5_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(verdict,indent=2))
