"""Plot measured controller timing; no real-time guarantee is inferred."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
fig,axes=plt.subplots(1,2,figsize=(12,4.4));labels=[];metrics=[]
for base,tag in [('room-admission','Admission v12'),('room-reserve','Reserve v13')]:
 for folder,backend in [('development-2' if base=='room-admission' else 'development-1','CPU'),('native-development-1','Gazebo')]:
  row=json.loads((Path('results')/base/folder/'mission-results.json').read_text())[0]
  ms=np.array([t['planner_compute_seconds']+t['guard_compute_seconds'] for t in row['control_trace']])*1000
  labels.append(tag+'\n'+backend);metrics.append([np.median(ms),np.quantile(ms,.95),max(ms)])
  if base=='room-reserve':axes[0].plot(np.arange(1,len(ms)+1),ms,label=backend,lw=.8,alpha=.85)
axes[0].axhline(100,color='red',ls='--',label='100 ms deadline');axes[0].set(xlabel='Recorded control step',ylabel='Planner + guard compute (ms)',title='v13: occasional deadline misses remain');axes[0].legend(fontsize=8)
x=np.arange(4);metrics=np.array(metrics)
for i,label in enumerate(['Median','95th percentile','Maximum']):axes[1].bar(x+(i-1)*.23,metrics[:,i],width=.23,label=label)
axes[1].axhline(100,color='red',ls='--');axes[1].set_xticks(x,labels,fontsize=8);axes[1].set(ylabel='Planner + guard compute (ms)',title='Retained development replays');axes[1].legend(fontsize=8)
fig.suptitle('Measured local timing; different controller paths and concurrent workloads');fig.tight_layout();a.output.parent.mkdir(exist_ok=True,parents=True);fig.savefig(a.output,dpi=160)
