"""World truth is confined to this offline evaluator, never the controller."""
import argparse,json
from pathlib import Path
import numpy as np
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
from echorescue_nav.room_patch_validation import attribute_patch

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('folder',type=Path);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    row=json.loads((a.folder/'mission-results.json').read_text())[0];scene=layout(row['seed']);static=np.array(scene['boxes']);movers=[Mover.from_dict(m) for m in scene['movers']]
    capture=row['measured_capture'][-1];trace=row['control_trace'][capture['control_number']-1]
    assert len(capture['hypotheses'])==len(trace['provisional_hypotheses'])
    cases=[]
    for q,r in zip(capture['hypotheses'],trace['provisional_hypotheses']):
        assert np.array_equal(q['centre'],r['centre']) and q['stamp']==r['stamp'] and q['retained']==r['retained']
        moving=np.array([m.box(q['stamp']) for m in movers]);cases.append(dict(hypothesis=q,attribution=attribute_patch(q['patch'],static,moving)))
    output=dict(scope='Offline evaluator-only attribution against simulator surfaces at each original observation time. No labels enter preflight or flight; static support is not permission to retire an object.',seed=row['seed'],control_number=capture['control_number'],guard_hypotheses_match=True,tolerance_m=.15,cases=cases)
    a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps({**{k:v for k,v in output.items() if k!='cases'},'cases':[dict(centre=c['hypothesis']['centre'],stamp=c['hypothesis']['stamp'],retained=c['hypothesis']['retained'],**c['attribution']) for c in cases]},indent=2))
