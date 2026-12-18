"""Publish measured evidence for the frozen v3 candidate after both gates finish."""
import csv,glob,hashlib,json,math,os,shutil
from collections import Counter
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from torch.utils.tensorboard import SummaryWriter

root=Path('runs/detour_v3');bundle=Path('models/planner_ppo_v3')
card=json.loads((bundle/'model.json').read_text())
cpu=json.loads((root/'final_cpu.json').read_text());physical=json.loads((root/'physical_final/results.json').read_text())
assert len(cpu['rows'])==500 and len(physical)==30,'Final evaluation is not finished'
families=['open','blocks','barrier','doorway','u_trap']
physical_summary=[]
for family in families:
 rows=[r for r in physical if r['family']==family]
 physical_summary.append(dict(family=family,episodes=len(rows),goals=sum(r['success'] for r in rows),collisions=sum(r['collision'] for r in rows),mean_path=float(np.mean([r['path_length'] for r in rows])),mean_steps=float(np.mean([r['steps'] for r in rows])),mean_seconds=float(np.mean([r['seconds'] for r in rows]))))
cpu_ok=all(r['goals']/r['episodes']>=.9 and r['collisions']/r['episodes']<=.02 for r in cpu['summary']) and sum(r['success'] for r in cpu['rows'])/500>=.95
physical_ok=all(r['goals']>=5 and r['collisions']==0 for r in physical_summary) and sum(r['success'] for r in physical)/30>=.9
holds=[r['hover'] for r in physical if r['success']]
settle_ok=all(h and h['displacement_m']<=.3 and h['speed_m_s']<=.2 and not h['collision'] for h in holds)
fault=json.loads((root/'fault_pilot.json').read_text())
fault_ok=len(fault)==20 and all(r['success'] and not r['collision'] and all(r['stop_checks']) for r in fault)
verdict=dict(cpu_pass=cpu_ok,gazebo_pass=physical_ok,settling_pass=settle_ok,fault_pilot_pass=fault_ok,cpu=cpu['summary'],gazebo=physical_summary,max_settle_displacement_m=max(h['displacement_m'] for h in holds),max_settle_speed_m_s=max(h['speed_m_s'] for h in holds),fault_episodes=len(fault),fault_goals=sum(r['success'] for r in fault),fault_collisions=sum(r['collision'] for r in fault))
(root/'verdict.json').write_text(json.dumps(verdict,indent=2))
assert cpu_ok and physical_ok and settle_ok and fault_ok,'Candidate has not passed all declared gates'
def interval(k,n):
 z=1.96;p=k/n;d=1+z*z/n;c=(p+z*z/(2*n))/d;h=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
 return [c-h,c+h]
card.update(status='passed_cpu_and_gazebo_detour_gates',results=verdict,confidence=dict(cpu_success_wilson95=interval(sum(r['success'] for r in cpu['rows']),500),cpu_collision_wilson95=interval(sum(r['collision'] for r in cpu['rows']),500),gazebo_success_wilson95=interval(sum(r['success'] for r in physical),30),gazebo_collision_wilson95=interval(sum(r['collision'] for r in physical),30)))
for source,name in ((root/'final_cpu.json','cpu_qualification.json'),(root/'physical_final/results.json','gazebo_qualification.json'),(root/'fault_pilot.json','fault_pilot.json'),(root/'acceptance.json','acceptance.json')):shutil.copy2(source,bundle/name)
card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bundle.glob('*.json') if p.name!='model.json'}
(bundle/'model.json').write_text(json.dumps(card,indent=2))
counts=Counter()
for filename in glob.glob(str(root/'planned_finetune/episodes*.csv.monitor.csv')):
 with open(filename) as f:
  next(f)
  for row in csv.DictReader(f):counts[row['family']]+=1
# Plot genuinely blocked cases and keep the small native pilot distinct.
fig,axes=plt.subplots(1,2,figsize=(12,4.3))
labels=['Open','Blocks','Barrier','Doorway','U-trap']
for ax,rows,title in ((axes[0],cpu['summary'],'CPU:100 fresh scenes per family'),(axes[1],physical_summary,'Gazebo:6 fresh scenes per family')):
 success=[r['goals']/r['episodes']*100 for r in rows];collision=[r['collisions']/r['episodes']*100 for r in rows];x=np.arange(5)
 ax.bar(x-.16,success,.32,label='Goal success',color='#247f79');ax.bar(x+.16,collision,.32,label='Collision',color='#d17646')
 ax.set(title=title,xticks=x,xticklabels=labels,ylim=(0,110),ylabel='Observed rate (%)')
 ax.axhline(90,linestyle='--',color='gray',alpha=.5);ax.legend(loc='lower left');ax.grid(axis='y',alpha=.15)
 for i,value in enumerate(success):ax.text(i-.16,value+1,f'{value:g}%',ha='center',fontsize=9)
fig.tight_layout();fig.savefig('results/planner-v3-qualification.png',dpi=150)
w=SummaryWriter(str(root/'qualification'))
for row in physical_summary:
 w.add_scalar('gazebo/'+row['family']+'/success',row['goals']/row['episodes'],131072);w.add_scalar('gazebo/'+row['family']+'/collision',row['collisions']/row['episodes'],131072)
w.add_scalar('gazebo_settle/max_speed',verdict['max_settle_speed_m_s'],131072);w.add_image('qualification/observed_rates',plt.imread('results/planner-v3-qualification.png')[:,:,:3],131072,dataformats='HWC');w.close()
lines=['# Planner-assisted PPO navigation v3','',
'**Passed the new detour acceptance gates.** This system builds an occupancy map from sensor returns, plans a route with A*, and supplies local waypoints to a trained PPO follower. The independent predictive shield remains active. Global route choice is classical planning; it is not an end-to-end neural route planner.', '',
'## Final results','',
'Each obstructed family has a blocked direct start-to-goal segment and a separately verified feasible route. The evaluator keeps that route as a witness; it is never supplied to the mapper, planner or policy. The open family is a control.', '',
'| Family | CPU goals /100 | CPU collisions | Gazebo goals /6 | Gazebo collisions |','|---|---:|---:|---:|---:|']
for c,g in zip(cpu['summary'],physical_summary):lines.append(f"| {c['family']} | {c['goals']} | {c['collisions']} | {g['goals']} | {g['collisions']} |")
lines+=['',f"CPU: {sum(r['success'] for r in cpu['rows'])}/500 goals, {sum(r['collision'] for r in cpu['rows'])}/500 collisions. Native Gazebo: {sum(r['success'] for r in physical)}/30 goals, {sum(r['collision'] for r in physical)}/30 collisions. Zero observed collisions is not a collision-free guarantee. The native study is a small pilot; confidence intervals are in the model card.", '',
'Final CPU scene IDs were 3000000000–3000000099; native IDs were 3100000000–3100000005, across five families. Training scene IDs were below 2147483648. The frozen candidate was chosen on separate development scenes before these evaluations. The thresholds were CPU ≥90% success per family and ≥95% overall, with ≤2% observed collisions per family; native ≥27/30 goals, at least5/6 per family, and zero collisions.', '',
'## Mapping and control','',
'- The mapper accepts only measured ray directions/ranges, localized pose, a target estimate, and the known room geofence. It does not accept obstacle boxes, evaluator witnesses, scene-family labels or a ground-truth obstacle map.',
'- Persistent 3D grid:0.25 m cells,0.65 m configured clearance plus0.10 m discretization buffer. Static occupied cells are retained; unknown cells are traversable with extra cost. Sensor updates occur every5 policy steps; A* replans every10 steps or when its path becomes blocked. Lookahead waypoints are limited to1.4 m and checked against the sensor map.',
'- The PPO follower receives the waypoint-relative goal, velocity, specific force and the original LiDAR features. CPU safety/mapping use an additional226-ray noisy scan. Native Gazebo uses its actual240-beam GPU LiDAR, IMU and odometry; sensor points are transformed using measured attitude. No analytic LiDAR fallback is used in native trials.',
'- The CPU model remains a velocity-servo surrogate. Native tests use the generated physical quadrotor and Gazebo MulticopterVelocityControl, half-speed action scaling and the previously documented final-approach controller. All native trials start fresh physics servers; the incomplete native reset path is not used.', '',
'## Training actually executed','',
'- 30000 synthetic goal/velocity states labelled by a proportional tracking rule,30 behavior-cloning epochs. Sensor feature distractors are included; labels do not use obstacle geometry.',
'- 65536 PPO transitions on all-heading local targets with progressive small clutter, followed by65536 PPO transitions on sensor-planned detours. Final selected model:131072 PPO transitions, training seed0.',
f"- Detour curriculum completed episode counts: {dict(counts)}. Each of the four workers changed family every4096 steps: blocks → broad barrier → offset doorway → U-trap.",
'- CPU-only Torch,2 threads,4 environments,256 rollout steps per worker,batch128,5 PPO epochs,learning rate1e-4,target KL0.025,64×64 MLP. The initial Gaussian log standard deviation was−1.5. Native rendering and all computation stayed local.',
'- Automatic checkpoint recovery was exercised on a copied training run:65536 →66560 steps, without rerunning behavior cloning. Policy/optimizer and curriculum progress resume; environment maps and episodes reset. Continuation is not bit-exact.', '',
'## Attribution and ablations','',
'The same20 development scene IDs per family were used for comparisons with a600-step budget. These comparisons are development evidence, not the final holdout.', '',
'| Variant | Open | Blocks | Barrier | Doorway | U-trap |','|---|---:|---:|---:|---:|---:|']
for name,filename in [('Old PPO + reactive/predictive shield, no map','old_unplanned_dev.json'),('Old PPO + sensor map/planner','old_policy_planned_dev.json'),('New trained PPO, no map/planner','new_policy_unplanned_dev.json'),('New trained PPO + sensor map/planner','finetuned_dev.json')]:
 result=json.loads((root/filename).read_text());lines.append('| '+name+' | '+' | '.join(f"{r['goals']}/{r['episodes']}" for r in result['summary'])+' |')
lines+=['',
'The mapping/planning addition is the principal route-finding gain. The new PPO is trained for local tracking, so its planner-off failure is expected. The older policy also benefits substantially from planning. Behavior-cloned, locally PPO-trained and detour-fine-tuned followers all passed100/100 development routes with the planner; mean U-trap steps fell from122.05 to106.10 to96.25 in that cohort. This is not evidence that the neural network independently learned global route selection.', '',
'## Faults, settling and tests','',
f"- Closed-loop CPU sensor-fault development pilot:{verdict['fault_goals']}/20 goals,{verdict['fault_collisions']} collisions. It includes a0.5 s LiDAR outage and20% random scan/feature dropout across all families. All outage ticks commanded zero; mapping and safety scan inputs were invalidated together. This is a limited pilot, not exhaustive fault qualification.",
f"- Every successful native route received a1 s zero-command settling check. Maximum displacement:{verdict['max_settle_displacement_m']:.3f} m; maximum final speed:{verdict['max_settle_speed_m_s']:.3f} m/s; no settling collision. Limits were0.30 m and0.20 m/s. This is a short settling check, not long-duration hover validation.",
'- Automated suite:30 tests passed, including observed-only occupancy memory, U-trap backtracking, blocked-but-reachable scene witnesses, stale-data stop, progressive training contracts and an actual frozen-policy U-trap regression.',
'- Original tracked EchoRescue application files remain unchanged. Existing runtime policies, flight gates and prior models are preserved.', '',
'## Run and reproduce','',
'From the lab directory:', '',
'```bash',
'# Run the packaged sensor-planned model:',
'.venv/bin/echorescue-nav-planned --family u_trap --episodes 5 --seed 3200000000',
'# Equivalent module command:',
'.venv/bin/python -m echorescue_nav.planned_model --family doorway --episodes 5',
'# Fresh reproduction of final CPU protocol:',
'.venv/bin/python scripts/eval_detours.py --model models/planner_ppo_v3/model.zip --episodes 100 --seed 3000000000 --out results/reproduced_v3_cpu.json',
'# Train from scratch or resume completed checkpoints:',
'.venv/bin/python scripts/train_waypoint.py',
'.venv/bin/python scripts/finetune_detours.py',
'# Native reproduction; use a fresh output directory or explicit --resume:',
'source /opt/ros/lyrical/setup.bash',
'export GZ_PARTITION=echorescue_detour_v3_reproduction',
'.venv/bin/python scripts/physical_detours.py --model models/planner_ppo_v3/model.zip --root runs/detour_v3/reproduction --seed 3100000000 --count 6',
'# Watch native route finding with the persistent GUI-only cutaway:',
'export GZ_PARTITION=echorescue_detour_v3_live QT_QPA_PLATFORM=xcb',
'.venv/bin/python scripts/gazebo_planned_live.py --family u_trap',
'```', '',
'The GUI cutaway plugin must be built with the documented CMake commands in README.md. Simulator/GUI processes require local display/socket permission. TensorBoard remains at http://127.0.0.1:6006/; new training runs and qualification metrics are under detour_v3.', '',
'## Evidence and limits','',
'`models/planner_ppo_v3/` contains the selected policy, source checksums, model card and embedded qualification evidence. `runs/detour_v3/` retains training checkpoints, intermediate and baseline evaluations, raw native traces and fault results.', '',
'This is one selected training seed on five parameterized static-room families with known10×10×4 m bounds and localized pose/goal. It does not establish general rescue navigation, unknown building-boundary handling, localization robustness, dynamic-obstacle behavior, acoustic-map planning, hard real-time guarantees, multi-drone coordination or real-flight safety. Unknown-space planning is optimistic and sensor faults are only partially tested. Native physics runs synchronously; reported control latencies are not a hard real-time certification. Broader maps, narrower passages, new topologies, longer hover tests and additional training seeds remain future work.', '',
'![Detour qualification](results/planner-v3-qualification.png)', '',
'![Actual U-trap trajectory](results/planner-v3-u-trap.png)', '']
Path('PLANNER_V3_RESULTS.md').write_text('\n'.join(lines))
print(json.dumps(verdict,indent=2))
