"""Evaluator-only validation of all predeclared V7 holdout scenes."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.stress_scenes import FAMILIES,make_scene,visibility_fraction,ScheduledMover
from echorescue_nav.dynamic_scenes import moving_collision
from echorescue_nav.geometry import swept_collision
from echorescue_nav.training import atomic_json
r=Path('runs/stress_v7');protocol=json.loads((r/'protocol.json').read_text());summary=[];invalid=[]
for backend in ['cpu','native']:
 count=protocol[f'final_{backend}_count_per_family'];first=protocol[f'final_{backend}_seed'];n=0
 for family in FAMILIES:
  for seed in range(first,first+count):
   s=make_scene(family,seed);m=s.movers[0];duration=np.linalg.norm(s.goal-s.start)/.75
   conflict=any(moving_collision(s.start+(s.goal-s.start)*t/duration,s.start+(s.goal-s.start)*min(t+.1,duration)/duration,s.movers,t,t+.1) for t in np.arange(0,duration,.1))
   visibility=visibility_fraction(s.start,m.box(0),s.boxes)
   endpoints=m.points if isinstance(m,ScheduledMover) else np.array([m.centre-m.amplitude,m.centre+m.amplitude])
   expanded=s.boxes+np.array([-m.half,m.half])
   static_hit=any(swept_collision(a,b,expanded,0.) for a,b in zip(endpoints[:-1],endpoints[1:]))
   valid=conflict and not static_hit and (not family.startswith('occluded') or visibility<=.25)
   if not valid:invalid.append(dict(backend=backend,family=family,seed=seed,conflict=conflict,visibility=visibility,actor_static_collision=static_hit))
   n+=1
 summary.append(dict(backend=backend,episodes=n,nominal_conflicts=n-sum(x['backend']==backend for x in invalid)))
result=dict(passed=not invalid,summary=summary,invalid=invalid);atomic_json(r/'scenario_validation.json',result);print(result);assert not invalid
