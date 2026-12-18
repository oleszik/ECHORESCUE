"""Evaluator-only leave-one-risk-out attribution; never alters a controller."""
import copy,json
from pathlib import Path
from scripts.analyze_view_feasibility import bound
from scripts.diagnose_room_view import diagnose
folder=Path('results/room-view/fresh-view-0')
row=json.loads((folder/'mission-results.json').read_text())[0]
record=row['control_trace'][-1]['measured_forecast'];results=[]
for i,q in enumerate(record['tracks']):
    altered=copy.deepcopy(record);altered['tracks'].pop(i);b=bound(altered);d=diagnose(altered)
    results.append(dict(removed_index=i,removed_hypothesis=q,optimistic_new_refuge_upper_bound_m=b['upper_bound_m'],sampled_model_admissible_programmes=d['admissible_model_programmes']))
out=dict(scope='Offline evaluator ablation only; removed risks remain active in every flight. This does not justify retiring any object.',seed=row['seed'],step=row['steps'],all_risks_upper_bound_m=bound(record)['upper_bound_m'],cases=results)
Path('results/room-view/risk-ablation.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
