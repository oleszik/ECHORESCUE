"""Plot actual measured paths and a recorded time-stamped backup programme."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from echorescue_nav.room_uncertain_world import layout

ap=argparse.ArgumentParser();ap.add_argument('result',type=Path);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
r=json.loads(a.result.read_text())[0];samples=r['samples'];scene=layout(r['seed']);path=np.array([s['position'] for s in samples])
# Choose a recorded turning plan; all coordinates below come from saved telemetry.
choices=[s for s in samples if len(s.get('timed_plan_positions',[]))==18]
s=max(choices,key=lambda s:float(np.linalg.norm(np.diff(np.asarray(s['timed_plan_positions']),n=2,axis=0),axis=1).sum()))
plan=np.array(s['timed_plan_positions']);hits=np.array(s['lidar_hits']);fig,axes=plt.subplots(1,2,figsize=(12,5))
ax=axes[0]
for lo,hi in scene['boxes']:
 lo=np.array(lo);hi=np.array(hi)
 if lo[2]<2.<hi[2] and max(hi[:2]-lo[:2])<10.1:ax.add_patch(Rectangle(lo[:2],*(hi-lo)[:2],color='slategray',alpha=.4))
ax.plot(path[:,0],path[:,1],lw=1,label='Measured flight path');ax.scatter(*path[0,:2],marker='s',label='Home');ax.scatter(*path[-1,:2],marker='x',label='Final position');ax.set(xlim=(0,10),ylim=(0,10),xlabel='x (m)',ylabel='y (m)',title=f"{r['backend']} / {len(r['room_results'])}/3 rooms / returned={r['returned']}");ax.set_aspect('equal');ax.legend(fontsize=8)
ax=axes[1]
if len(hits):ax.scatter(hits[:,0],hits[:,1],s=7,c='gray',alpha=.45,label='Recorded LiDAR returns')
ax.plot(plan[:,0],plan[:,1],c='orange',label='Proposed timed backup');dots=ax.scatter(plan[:,0],plan[:,1],c=np.arange(1,19)*.1,cmap='plasma',s=25);ax.scatter(*np.array(s['position'])[:2],marker='x',c='black',label='Recorded drone position');ax.set(xlim=(plan[:,0].min()-1,plan[:,0].max()+1),ylim=(plan[:,1].min()-1,plan[:,1].max()+1),xlabel='x (m)',ylabel='y (m)',title=f"Recorded plan at step {s['step']}; {s['backup_kind']}");ax.set_aspect('equal');ax.legend(fontsize=8);fig.colorbar(dots,ax=ax,label='Forecast time (s)')
fig.suptitle('Development evidence: finite-horizon plans, no qualification claim');fig.tight_layout();a.output.parent.mkdir(exist_ok=True,parents=True);fig.savefig(a.output,dpi=150)
