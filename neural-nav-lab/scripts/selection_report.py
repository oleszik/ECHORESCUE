"""Summarize frozen qualification artifacts; do not select on final-test metrics."""
import json,os
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path('runs/model-search')
card=json.loads(Path('models/selected_cpu_ppo/model.json').read_text())
physical=json.loads((root/'physical_final/results.json').read_text())
assert len(physical)==30, 'Physical validation is not finished'
levels=[]
for level in range(3):
 rows=[r for r in physical if r['level']==level]
 levels.append(dict(level=level,episodes=len(rows),goals=sum(r['success'] for r in rows),collisions=sum(r['collision'] for r in rows),timeouts=sum(not r['success'] and not r['collision'] for r in rows)))
verdict=dict(cpu_pass=all(r['success_rate']>=.9 and r['collision_rate']<=.02 for r in card['results']),physical_pilot_pass=all(r['goals']>=9 and r['collisions']==0 for r in levels),physical=levels,physical_scope='30-scene pilot, not a population-level safety qualification')
(root/'verdict.json').write_text(json.dumps(verdict,indent=2))
card['physical_pilot']=verdict
Path('models/selected_cpu_ppo/model.json').write_text(json.dumps(card,indent=2))
fig,axes=plt.subplots(1,2,figsize=(10,4))
for ax,rows,title in ((axes[0],card['results'],'CPU: 200 fresh noisy scenes per level'),(axes[1],levels,'Gazebo: 10 fresh scenes per level')):
 n=np.array([200 if 'success_rate' in r else r['episodes'] for r in rows])
 success=np.array([r['goals'] for r in rows])/n*100
 collisions=np.array([r['collisions'] for r in rows])/n*100
 x=np.arange(3)
 ax.bar(x-.16,success,.32,label='Goal success',color='#287e71')
 ax.bar(x+.16,collisions,.32,label='Collision',color='#d77a46')
 for index,value in enumerate(success):ax.text(index-.16,value+1,f'{value:g}%',ha='center',fontsize=9)
 ax.set(title=title,xlabel='Difficulty level',ylabel='Observed rate (%)',xticks=x,ylim=(0,110))
 ax.axhline(90,linestyle='--',color='gray',alpha=.5);ax.legend(loc='lower left');ax.grid(axis='y',alpha=.15)
fig.tight_layout();fig.savefig('results/selected-qualification.png',dpi=150)
lines=['# Selected navigation model','',
'**CPU acceptance passed.** The selected system is a frozen PPO LiDAR policy plus a denser LiDAR safety scan and predictive command filter. The neural weights alone do not deliver the reported result.', '',
'## Fresh CPU qualification','',
'Before evaluation, the gate was fixed at at least 90% goal success and at most 2% observed collisions at each level 0–2, on 200 new scenes per level. The final conservative candidate used seeds 70000–70199, separate from development seeds 21000–21199. It was selected from development results, then frozen before this final test.', '',
'| Difficulty | Goals / 200 | Collisions / 200 | Success |','|---|---:|---:|---:|']
for row in card['results']:lines.append(f"| {row['level']} | {row['goals']} | {row['collisions']} | {row['success_rate']:.1%} |")
lines+=['',f"Total: {sum(r['goals'] for r in card['results'])}/600 goals, {sum(r['collisions'] for r in card['results'])}/600 collisions. Observed zero collisions is not a collision-free guarantee. The model card includes Wilson 95% intervals; zero events in 200 trials still admits a nonzero underlying risk.", '',
'## Physical Gazebo validation','',
'The same learned weights run with native Gazebo LiDAR/IMU, half-speed commands, a 0.60 m predictive clearance, a 2 m/s² acceleration predictor, and a proportional final approach within 1 m of the goal. The CPU stack uses its original PPO action directly through the predictive shield; the physical adapter is a separate control configuration.', '',
'The first direct transfer completed 4/6 routes with two collisions. Slower commands and larger clearance achieved 5/6 with no collisions, but one route stalled 0.57 m from its target. The final-approach controller resolved this in development (6/6). After freezing those changes, the physical pilot used entirely new seeds 32000–32009 at each difficulty.', '',
'| Difficulty | Goals / 10 | Collisions / 10 | Timeouts / 10 |','|---|---:|---:|---:|']
for row in levels:lines.append(f"| {row['level']} | {row['goals']} | {row['collisions']} | {row['timeouts']} |")
lines+=['',f"Physical pilot gate passed: **{verdict['physical_pilot_pass']}**. This is a small transfer study, not a full physical or real-aircraft safety qualification.", '',
'## What changed and what was retained','',
'- Selected weights: PPO, LiDAR training seed 2, 262,144 training transitions. `models/selected_cpu_ppo/model.zip` contains the policy and optimizer state; the loader verifies its SHA-256.',
'- The final CPU safety stack uses an additional 226-ray noisy 3D LiDAR scan, 0.60 m clearance, seven predicted 0.1 s motion steps and local alternative command candidates. Policy inputs remain the original 48 LiDAR rays, target estimate, velocity and IMU. This improvement combines more safety sensing and predictive control; it is not evidence that PPO alone improved.',
'- The shield reads sensor points and velocity, not obstacle boxes or the goal. The physical final approach uses the already-assumed target/localization estimate. No paid cloud services or real aircraft were used.',
'- Matched development baseline (same 200 scenes per level): original sparse reactive stack successes 99.5%, 93%, 87%, with collisions 0%, 5.5%, 11.5%. The final dense predictive stack reached 99%, 98.5%, 97%, with zero collisions in that cohort.',
'- The earlier 0.40 m candidate passed its first 600-scene CPU holdout (98%, 96%, 98%; five total collisions), but an extra 10-scene demo had one collision. Both results are preserved. The more conservative 0.60 m candidate was then selected using development scenes and tested on a new 600-scene holdout. Its extra 10-scene demo completed 10/10 with no collisions.',
'- All original pilot and nine extended sensor/seed runs are preserved. An optional extra training branch was stopped after its latest complete checkpoint at 466,944 steps because an earlier frozen policy with better safety control met the gate; that later branch was not selected on the final cohort.',
'- The existing EchoRescue runtime defaults and original tracked source remain unchanged. Qualification is limited to the tested single-drone simulated room distribution, known target localization and levels 0–2. Level 3, harder maps, moving obstacles, richer acoustic propagation and real-flight qualification remain untested.', '',
'## Run the selected CPU stack','',
'From this lab directory:', '',
'```bash',
'.venv/bin/python -m echorescue_nav.selected --difficulty 2 --episodes 20 --seed 80000 --out results/selected_new_rollouts.json',
'.venv/bin/python -m pytest -q',
'# Reproduce the exact frozen CPU qualification:',
'.venv/bin/python scripts/search_probe.py --run runs/model-search/candidate_262k_dense_predictive --episodes 200 --seed 70000 --clearance .6 --out results/reproduced_qualification.json',
'# Reproduce the physical pilot; requires ROS sourcing and local socket permission:',
'source /opt/ros/lyrical/setup.bash',
'export GZ_PARTITION=echorescue_neural_search',
'.venv/bin/python scripts/physical_search.py --root runs/model-search/physical_reproduction --seed 32000 --count 10',
'```', '',
'Keep the physical adapter and simulator worlds together. CPU and Gazebo controllers are distinct configurations; loading only the zip into an arbitrary drone controller does not reproduce these results.', '',
'## Evidence','',
'- `models/selected_cpu_ppo/model.json`: model card, thresholds, checksums and confidence intervals.',
'- `models/selected_cpu_ppo/qualification.json`: all 600 final CPU episode records.',
'- `runs/model-search/verdict.json`: machine-readable verdict and physical counts.',
'- `runs/model-search/physical_final/results.json`: all 30 physical traces.',
'- `results/search-tests.txt`: automated tests, including selected-model checksum checks.',
'- `runs/model-search/`: preserved failed and successful development experiments.', '',
'![Qualification](results/selected-qualification.png)', '',
'![Selected CPU trajectory](results/selected-v2-trajectory.png)', '']
Path('SELECTED_MODEL.md').write_text('\n'.join(lines))
print(json.dumps(verdict,indent=2))
