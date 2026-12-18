"""Plot measured scan checks, including sustained temporary caution."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
summary=json.loads(Path('results/room-provisional/perception-summary.json').read_text())['cohorts'];fig,axes=plt.subplots(1,2,figsize=(12,4.4))
counts=[r['static_persistent_provisional_scans'] for r in summary];axes[0].bar(np.arange(len(counts)),counts,color=['slategray']*7+['steelblue','seagreen']);axes[0].set_xticks(np.arange(len(counts)),[str(i) for i in range(1,9)]+['Fresh']);axes[0].set(xlabel='Development prototype / frozen fresh validation',ylabel='Static scans with a persistent individual hypothesis',title='Declared per-hypothesis check (960 static scans each)')
root=Path('experiments/room_provisional_perception_validation_1');rows=json.loads((root/'summary.json').read_text())['cases'];chosen=None;longest=-1
for row in rows:
 if row['occupants']:continue
 records=json.loads((root/f"{row['seed']}-{row['zone']}-0.json").read_text())['frames'];run=0;maximum=0
 for r in records:run=run+1 if r['provisional'] else 0;maximum=max(maximum,run)
 if maximum>longest:longest=maximum;chosen=(row,records)
row,records=chosen;axes[1].step([r['stamp'] for r in records],[r['provisional'] for r in records],where='post',label='Temporary provisional hypotheses');axes[1].set(xlabel='Replay time (s)',ylabel='Provisional count',title=f"Fresh static scene: sustained temporary caution\n{row['seed']} / {row['zone']}");axes[1].legend(fontsize=8)
fig.suptitle('Provisional-risk scan evidence; flight qualification still failed');fig.tight_layout();a.output.parent.mkdir(exist_ok=True,parents=True);fig.savefig(a.output,dpi=160)
