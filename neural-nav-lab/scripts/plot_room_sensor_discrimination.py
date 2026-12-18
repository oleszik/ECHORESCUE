"""Standalone component-benchmark figure; no mission success is plotted."""
import argparse,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--input',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new figure filename')
    groups=json.loads(a.input.read_text())['groups'];profiles=['baseline','responsive15','dense117'];labels=['Baseline','15 extra rays','117 extra rays']
    fig,axes=plt.subplots(1,2,figsize=(11,4.4),layout='constrained')
    for profile,label in zip(profiles,labels):
        rows=sorted([g for g in groups if g['profile']==profile and g['view']=='stationary' and g['scene']=='static_edge' and g['pose_component_bound_m']==.03],key=lambda g:g['noise_sigma_m'])
        axes[0].plot([g['noise_sigma_m']*100 for g in rows],[100*g['static_alarm_sequences']/g['sequences'] for g in rows],marker='o',label=label)
    axes[0].set(xlabel='Range noise standard deviation (cm)',ylabel='Static sequences with residual alarm (%)',title='Static-source ambiguity',ylim=(-3,103));axes[0].legend(fontsize=9);axes[0].grid(alpha=.25)
    for offset,view,label in [(-.18,'stationary','Stationary'),(.18,'lateral','14 cm lateral viewpoint change')]:
        rows=[next(g for g in groups if g['profile']==profile and g['view']==view and g['scene']=='between_beams' and g['noise_sigma_m']==0 and g['pose_component_bound_m']==0) for profile in profiles]
        axes[1].bar(np.arange(3)+offset,[100*(1-g['geometric_miss_sequences']/g['sequences']) for g in rows],width=.34,label=label)
    axes[1].set(xticks=np.arange(3),xticklabels=labels,ylabel='Sequences geometrically sampling obstacle (%)',title='Thin obstacle between beams',ylim=(0,119));axes[1].legend(fontsize=8);axes[1].grid(axis='y',alpha=.25)
    fig.suptitle('Controlled sensor benchmark — component results, not flight qualification',fontsize=12)
    fig.supxlabel('16 trials per condition; paired seeds across treatments. Left: residual pose error ≤3 cm per axis.\nRight: clean geometry; 4% dropout assessed separately. Occluded obstacle remains unseen.',fontsize=9)
    fig.savefig(a.output,dpi=160);plt.close(fig)

if __name__=='__main__':main()
