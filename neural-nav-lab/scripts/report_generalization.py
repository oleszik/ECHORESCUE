"""Summarize completed frozen v4 qualification without altering its verdict."""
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
root=Path('runs/generalization_v4');bundle=Path('models/planner_ppo_v4')
cpu=json.loads((root/'final_cpu.json').read_text());native=json.loads((root/'final_native.json').read_text());card=json.loads((bundle/'candidate.json').read_text())
assert cpu['passed'] and native['passed'] and card['status']=='passed_cpu_and_native_generalization_gates'
assert len(cpu['rows'])==1000 and len(native['rows'])==100
summary=[]
for f in FAMILIES:
 c=[x for x in cpu['rows'] if x['family']==f];g=[x for x in native['rows'] if x['family']==f]
 summary.append(dict(family=f,cpu_goals=sum(x['success'] for x in c),cpu_collisions=sum(x['collision'] for x in c),native_goals=sum(x['success'] for x in g),native_collisions=sum(x['collision'] for x in g),cpu_mean_steps=float(np.mean([x['steps'] for x in c])),native_mean_steps=float(np.mean([x['steps'] for x in g])),native_mean_path_m=float(np.mean([x['path_length'] for x in g])),native_mean_control_ms=float(np.mean([x['mean_control_ms'] for x in g]))))
holds=[x['hover'] for x in native['rows'] if x['success']]
verdict=dict(summary=summary,cpu_goals=sum(x['success'] for x in cpu['rows']),native_goals=sum(x['success'] for x in native['rows']),max_settle_displacement_m=max(x['displacement_m'] for x in holds),max_settle_speed_m_s=max(x['speed_m_s'] for x in holds),model_sha256=card['model_sha256'])
atomic_json(root/'verdict.json',verdict)
for filename in ['final_cpu.json','final_native.json','protocol.json','selection.json','verdict.json']:shutil.copy2(root/filename,bundle/filename)
card['results']=verdict;card['evidence_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in bundle.glob('*.json') if p.name!='candidate.json'};atomic_json(bundle/'candidate.json',card)
fig,axes=plt.subplots(1,2,figsize=(12,4.5))
for ax,backend,n in zip(axes,['cpu','native'],[200,20]):
 rates=[x[backend+'_goals']/n*100 for x in summary];x=np.arange(5)
 ax.bar(x,rates,color='#218b83');ax.set(xticks=x,xticklabels=[f.replace('_','\n') for f in FAMILIES],ylim=(0,110),ylabel='Observed success (%)',title=f'{backend.upper()}: {n} untouched routes per family');ax.axhline(95,color='gray',linestyle='--')
 for i,v in enumerate(rates):ax.text(i,v+1,f'{v:g}%',ha='center')
fig.tight_layout();fig.savefig('results/generalization-v4-qualification.png',dpi=150)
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
fig2.suptitle('Actual native Gazebo flight paths — one untouched trial per layout');fig2.tight_layout();fig2.savefig('results/generalization-v4-paths.png',dpi=150)
w=SummaryWriter(str(root/'qualification'))
for x in summary:
 for backend,n in [('cpu',200),('native',20)]:
  w.add_scalar(f'{backend}/{x["family"]}/success',x[backend+'_goals']/n,196608);w.add_scalar(f'{backend}/{x["family"]}/collisions',x[backend+'_collisions'],196608)
w.add_image('qualification/results',plt.imread('results/generalization-v4-qualification.png')[:,:,:3],196608,dataformats='HWC');w.close()
lines=['# V4 actual qualification results','',f"Frozen planner-assisted PPO passed: **{verdict['cpu_goals']}/1000 CPU goals and {verdict['native_goals']}/100 native Gazebo goals**, zero observed collisions.",'','| Layout | CPU goals /200 | CPU collisions | Native goals /20 | Native collisions |','|---|---:|---:|---:|---:|']
for x in summary:lines.append(f"| {x['family']} | {x['cpu_goals']} | {x['cpu_collisions']} | {x['native_goals']} | {x['native_collisions']} |")
lines+=['',f"Selected fine-tuning seed: {card['selected']['seed']}. Each seed added 65,536 PPO transitions to the preserved V3 model, ending at 196,608 cumulative transitions. Selection used 100 separate development routes per seed, before either holdout. Model SHA256: `{card['model_sha256']}`.",'',f"Arrival settling: maximum one-second displacement {verdict['max_settle_displacement_m']:.3f} m; maximum final speed {verdict['max_settle_speed_m_s']:.3f} m/s. All native trials used fresh servers and actual native LiDAR/IMU/multicopter dynamics.",'','Zero observed collisions does not establish zero underlying risk. For zero events, the approximate one-sided 95% upper rate is 3/N: 0.3% on CPU and 3% in native trials. These are samples from bounded procedural families, rather than arbitrary buildings.','', 'The global route comes from sensor mapping and A*. PPO supplies local waypoint tracking. No obstacle boxes or evaluator witnesses enter the runtime agent. Additional dense range noise was 0.025 m standard deviation, with 4% ray dropout. Exact localization, fixed native heading, static box geometry and no additional transport delay remain limitations. Moving obstacles, localization drift, delay robustness, dynamic attitude randomization, real acoustic effects and real flight have not been qualified.','', 'See [GENERALIZATION_V4.md](GENERALIZATION_V4.md) for commands, data splits and criteria. The original application and qualified V3 remain preserved. The complete per-trial traces, candidate scores and protocol are in `runs/generalization_v4/`; compact evidence is also bundled with `models/planner_ppo_v4/`.','', '![Observed results](results/generalization-v4-qualification.png)','','![Actual native trajectories](results/generalization-v4-paths.png)','']
Path('GENERALIZATION_V4_RESULTS.md').write_text('\n'.join(lines));print(json.dumps(verdict,indent=2))
