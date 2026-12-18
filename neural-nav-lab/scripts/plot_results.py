"""Render measured training curves and paired held-out ablation results."""
import csv
import json
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

rows=json.loads(Path('runs/comparison.json').read_text())
fig,axes=plt.subplots(1,2,figsize=(11,4.2))
for sensors in ('lidar','acoustic','combined'):
    worker_returns=[]
    for file in Path(f'runs/{sensors}_seed0').glob('episodes_*.csv.monitor.csv'):
        # SB3 Monitor appends .monitor.csv if needed.
        with file.open() as f:
            lines=[line for line in f if not line.startswith('#') and not line.startswith('r,')]
        worker_returns.append([float(line.split(',')[0]) for line in lines if line.strip()])
    worker_returns=[x for x in worker_returns if x]
    if worker_returns:
        length=min(map(len,worker_returns))
        episodes=np.mean([x[:length] for x in worker_returns],axis=0)
        window=min(20,len(episodes))
        means=np.convolve(episodes,np.ones(window)/window,mode='valid')
        axes[0].plot(np.arange(len(means))+window,means,label=sensors)
for j,sensors in enumerate(('lidar','acoustic','combined')):
    subset=sorted([r for r in rows if r['config']['sensors']==sensors and r['safety']],key=lambda r:r['difficulty'])
    axes[1].bar(np.arange(len(subset))+(j-1)*.23,[r['success_rate']*100 for r in subset],width=.23,label=sensors)
axes[0].set(title='Training return (4-worker mean, 20-episode average)',xlabel='Completed episode index per worker',ylabel='Episode return')
axes[1].set(title='Held-out goal success, safety enabled',xlabel='Obstacle difficulty level',ylabel='Success (%)',xticks=range(3),ylim=(0,100))
for ax in axes:
    ax.legend(); ax.grid(axis='y',alpha=.2)
fig.tight_layout(); fig.savefig('results/training-comparison.png',dpi=150)
