"""Evaluator-only proof that every scheduled actor conflicts with a nominal flight."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.dynamic_scenes import make_scene,FAMILIES,moving_collision
from echorescue_nav.training import atomic_json
import argparse
a=argparse.ArgumentParser();a.add_argument('--root',default='runs/dynamic_v6');args=a.parse_args()
root=Path(args.root);p=json.loads((root/'protocol.json').read_text());summary=[];invalid=[]
for backend in ['cpu','native']:
 start=p['final_'+backend+'_seed_start'];count=p['final_'+backend+'_count_per_family'];actors=0;conflicts=0
 for family in FAMILIES:
  for seed in range(start,start+count):
   s=make_scene(family,seed);duration=np.linalg.norm(s.goal-s.start)/.75
   for i,m in enumerate(s.movers):
    actors+=1;hit=False
    for t in np.arange(0,duration,.1):
     a=s.start+(s.goal-s.start)*min(t/duration,1.);b=s.start+(s.goal-s.start)*min((t+.1)/duration,1.)
     if moving_collision(a,b,[m],t,t+.1):hit=True;break
    conflicts+=int(hit)
    if not hit:invalid.append(dict(backend=backend,family=family,seed=seed,mover=i))
 summary.append(dict(backend=backend,episodes=count*len(FAMILIES),actors=actors,nominal_conflicts=conflicts))
result=dict(passed=not invalid,summary=summary,invalid=invalid);atomic_json(root/'counterfactual_validation.json',result);print(result,flush=True)
assert not invalid,'Scheduled obstacle misses nominal route'
