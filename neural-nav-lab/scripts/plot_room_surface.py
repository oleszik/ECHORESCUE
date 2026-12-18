"""Plot actual paired perception controls and forced native approach traces."""
import json,os
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-room-surface-mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Circle

def main():
 root=Path('experiments/room_surface_holdout_1');fig,axes=plt.subplots(1,2,figsize=(11,4.6))
 for offset,name,label,color in [(-.18,'baseline','Frozen v6','#bf7153'),(.18,'holdout','Surface evidence v7','#278992')]:
  d=json.loads(Path(f'experiments/room_surface_perception_{name}_1/summary.json').read_text());static=[c for c in d['cases'] if not c['occupants']]
  values=[sum(c.get(key,0) for c in static) for key in ['confirmed_track_scans','raw_hazard_scans']];x=np.arange(2)+offset;axes[0].bar(x,values,.34,label=label,color=color)
  for xx,n in zip(x,values):axes[0].text(xx,n+4,str(n),ha='center')
 axes[0].set_xticks([0,1],['Confirmed motion','Approaching hazard']);axes[0].set_ylabel('Static-control scans with false trigger / 960');axes[0].set_ylim(0,300);axes[0].legend();axes[0].set_title('Identical noisy/delayed scan sequences')
 folder=Path('results/room-surface/encounter-recorded-2');r=json.loads((folder/'results.json').read_text())[0];scene=json.loads((folder/f'encounter_{r["seed"]}.json').read_text())
 ax=axes[1]
 for lo,hi in np.asarray(scene['boxes']):
  if lo[2]<2.<hi[2]:ax.add_patch(Rectangle(lo[:2],*(hi-lo)[:2],color='#dddddd'))
 drone=np.array([t['position'] for t in r['frames']]);actor=np.array([t['mover_positions'][0] for t in r['frames']]);ax.plot(drone[:,0],drone[:,1],color='#278992',label='Actual drone flight');ax.plot(actor[:,0],actor[:,1],color='#8959a7',label='Actual occupant trajectory');ax.scatter(*scene['start'][:2],marker='x',s=65,color='#bf7153',label='Stationary counterfactual')
 closest=actor[np.argmin(np.linalg.norm(actor[:,:2]-np.array(scene['start'])[:2],axis=1))];half=np.array(scene['movers'][0]['half']);ax.add_patch(Rectangle(closest[:2]-half[:2],*(2*half[:2]),facecolor='#8959a7',alpha=.25));ax.add_patch(Circle(scene['start'][:2],.22,facecolor='#bf7153',alpha=.20))
 ax.set(xlim=(3.7,7.3),ylim=(max(0.,drone[:,1].min()-.3),5.5),xlabel='World x (m)',ylabel='World y (m)',title=f'Forced Gazebo approach\nMinimum body clearance: {r["minimum_body_clearance_m"]:.3f} m');ax.set_aspect('equal');ax.legend(fontsize=8,loc='upper left')
 fig.suptitle('Measured perception improvement and physical avoidance — not mission qualification',fontsize=11);fig.tight_layout();fig.savefig(root/'benchmark.png',dpi=150);plt.close(fig)
if __name__=='__main__':main()
