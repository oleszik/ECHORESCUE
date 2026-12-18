"""Evaluator-only command-space comparison; no truth supplied to navigation."""
import json,os
from pathlib import Path
from types import SimpleNamespace
import numpy as np
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-coherent-mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from echorescue_nav.room_motion_forecast import MotionForecast

def main():
 root=Path('results/room-coherent/feasibility-diagnostic-1');s=json.loads((root/'snapshot.json').read_text());tags=json.loads((root/'static-association-postmortem.json').read_text())['evaluator_static_proxy_indices']
 tracks=[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in s['tracks']]
 x,y=np.meshgrid(np.linspace(-.5,.5,101),np.linspace(-.5,.5,101));mask=x*x+y*y<=.25+1e-12;commands=np.c_[x[mask],y[mask],np.zeros(mask.sum())]
 fig,axes=plt.subplots(1,2,figsize=(10,4.7),sharex=True,sharey=True)
 for ax,t,title in [(axes[0],tracks,'Captured model'),(axes[1],[q for i,q in enumerate(tracks) if i not in tags],'Evaluator counterfactual: fixed clutter stays static')]:
  f=MotionForecast(s['position'],s['now'],np.array(s['relative_static_points']),t,[(h['stamp'],np.array(h['points'])) for h in s['hazards']],s['acceleration'],s['unknown_speed']);bounds=f.rollout(commands,s['velocity'])[0]
  z=np.full(x.shape,np.nan);z[mask]=bounds;im=ax.pcolormesh(x,y,z,shading='auto',cmap='viridis',vmin=-.6,vmax=1.5)
  if np.nanmin(z)<=.65<=np.nanmax(z):ax.contour(x,y,z,levels=[.65],colors=['white'],linewidths=1.2)
  ax.set(title=title,xlabel='Command x',ylabel='Command y');ax.set_aspect('equal');ax.text(.02,.02,f'{int(np.count_nonzero(bounds>=.65))}/{len(bounds)} sampled commands meet 0.65 m',transform=ax.transAxes,color='white',fontsize=8,bbox=dict(facecolor='black',alpha=.5))
 fig.subplots_adjust(left=.08,right=.86,bottom=.15,top=.81,wspace=.25);cax=fig.add_axes([.89,.2,.02,.53]);fig.colorbar(im,cax=cax,label='Modeled minimum clearance (m)')
 fig.suptitle('False moving-body association can eliminate certified escape commands',fontsize=12);fig.text(.5,.04,'Horizontal command slice (z=0); static hit points and true-actor hazards retained.\nTruth labels are evaluator-only; this is not flight qualification.',ha='center',fontsize=8)
 fig.savefig(Path('experiments/room_coherent_holdout_1/association-postmortem.png'),dpi=150);plt.close(fig)
if __name__=='__main__':main()
