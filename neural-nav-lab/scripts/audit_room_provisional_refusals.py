"""Offline evaluator association; these labels never enter navigation."""
import argparse,json
from pathlib import Path
import numpy as np
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
ap=argparse.ArgumentParser();ap.add_argument('--summary',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();r=json.loads(a.summary.read_text());audit=[]
for run in r['runs']:
 for c in run.get('cases',[]):
  scene=layout(c['seed']);boxes=np.array(scene['boxes']);actors=[Mover.from_dict(m) for m in scene['movers']]
  if c['first_uncertified'] is None:continue
  for q in c['first_uncertified']['provisional_hypotheses']:
   p=np.array(q['centre']);static=float(np.linalg.norm(np.maximum(np.maximum(boxes[:,0]-p,p-boxes[:,1]),0),axis=1).min());dynamic=float(min(np.linalg.norm(np.maximum(np.abs(p-m.position(q['stamp']))-m.half,0)) for m in actors));audit.append(dict(run=run['folder'],centre=q['centre'],stamp=q['stamp'],static_box_distance_m=static,actor_reference_box_distance_m=dynamic,static_supported=static<=.2,actor_supported=dynamic<=.2))
a.output.write_text(json.dumps(dict(scope='Offline evaluator-only association; 0.20m tolerance; native actor positions are scene path references, not controller inputs',hypotheses=audit),indent=2)+'\n');print(json.dumps(dict(hypotheses=len(audit),static_supported=sum(q['static_supported'] for q in audit),actor_supported=sum(q['actor_supported'] for q in audit))))
