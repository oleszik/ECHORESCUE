"""Read-only postmortem of the rejected moving-room cohort's raw traces."""
import json,os
from pathlib import Path
import numpy as np
from echorescue_nav.training import atomic_json
ROOT=Path('experiments/room_traffic_holdout_1')
def main():
 rows=[];example=None
 for f in sorted(ROOT.glob('*/mission-results.json')):
  for r in json.loads(f.read_text()):
   t=r['control_trace'];holds=[x for x in t if np.linalg.norm(x['safe_command'])<1e-9 and np.isfinite(x['predicted_clearance_m']) and x['predicted_clearance_m']<.65]
   if r['collision']:
    last=t[-1];rows.append(dict(job=f.parent.name,seed=r['seed'],beacon_present=r['beacon_present'],collision_step=r['steps'],predicted_unsafe_hold_steps=len(holds),last_command=last['safe_command'],last_predicted_clearance_m=last['predicted_clearance_m'],last_sensor_age_s=last['control_sensor_age'],last_motion_tracks=last['motion_tracks'],phase=last['mission_phase'],last_moving_step=max((x['step'] for x in t if np.linalg.norm(x['safe_command'])>1e-9),default=None)))
    if example is None and r['backend']=='cpu':example=r
 atomic_json(ROOT/'collision-postmortem.json',dict(scope='Read-only simulation trace diagnosis; not a new experiment or a controller input',collision_cases=rows,collisions_while_holding=sum(int(np.linalg.norm(r['last_command'])<1e-9) for r in rows),collisions_with_fresh_lidar=sum(r['last_sensor_age_s']<=.35 for r in rows)))
 if example is not None:
  os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-room-traffic-mpl')
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  from matplotlib.patches import Rectangle
  from echorescue_nav.room_traffic_world import layout
  from echorescue_nav.dynamic_scenes import Mover
  data=layout(example['seed']);fig,axes=plt.subplots(1,2,figsize=(11,4.7))
  for lo,hi in data['boxes'][6:]:axes[0].add_patch(Rectangle(lo[:2],hi[0]-lo[0],hi[1]-lo[1],color='#919aa5',alpha=.6))
  path=np.array([s['position'] for s in example['samples']]);axes[0].plot(path[:,0],path[:,1],color='#167f99',label='Estimated drone path');axes[0].scatter(*path[-1,:2],color='#e05f36',marker='x',s=70,label='Collision episode end')
  for i,d in enumerate(data['movers']):
   m=Mover.from_dict(d);t=np.linspace(0,2*np.pi/m.omega,120);p=np.array([m.position(x) for x in t]);axes[0].plot(p[:,0],p[:,1],':',color='#9850a8',label='Occupant trajectory' if i==0 else None);b=m.box(example['steps']*.1);axes[0].add_patch(Rectangle(b[0,:2],.5,.5,color='#9850a8',alpha=.7))
  axes[0].set(xlim=(0,10),ylim=(0,10),xlabel='World x (m)',ylabel='World y (m)',title=f'CPU failure seed {example["seed"]}');axes[0].set_aspect('equal');axes[0].legend(fontsize=7)
  trace=example['control_trace'][-100:];time=np.array([q['step']*.1 for q in trace]);minimum=np.array([q['predicted_clearance_m'] for q in trace]);minimum[~np.isfinite(minimum)]=np.nan
  axes[1].plot(time,minimum,color='#e05f36',label='Predicted minimum clearance (m)');axes[1].axhline(.65,color='#333',linestyle='--',label='Moving-command floor (0.65 m)');axes[1].plot(time,[np.linalg.norm(q['safe_command']) for q in trace],color='#167f99',label='Issued command norm');axes[1].set(xlabel='Simulation time (s)',ylabel='Clearance / command norm',title='Holding does not avoid an approaching body');axes[1].legend(fontsize=7);fig.tight_layout();fig.savefig(ROOT/'collision-postmortem.png',dpi=150);plt.close(fig)
 print(json.dumps(dict(collision_cases=len(rows),collisions_while_holding=sum(int(np.linalg.norm(r['last_command'])<1e-9) for r in rows))))
if __name__=='__main__':main()
