"""Evaluator-only validation of all predeclared V7 holdout scenes."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.reveal_scenes import FAMILIES,make_scene,visibility_fraction,ScheduledMover
from echorescue_nav.dynamic_scenes import moving_collision
from echorescue_nav.geometry import swept_collision
from echorescue_nav.training import atomic_json
r=Path('runs/reveal_v8');protocol=json.loads((r/'protocol.json').read_text());summary=[];invalid=[];references=[]
for backend in ['cpu','native']:
 count=protocol[f'final_{backend}_count_per_family'];first=protocol[f'final_{backend}_seed'];n=0
 for family in FAMILIES:
  for seed in range(first,first+count):
   s=make_scene(family,seed);m=s.movers[0];duration=np.linalg.norm(s.goal-s.start)/.75
   def reference(t):return s.start+(s.goal-s.start)*np.clip((t-s.survey_hold_s)/duration,0,1)
   conflict=any(moving_collision(reference(t),reference(t+.1),s.movers,t,t+.1) for t in np.arange(0,duration+s.survey_hold_s,.1))
   visibility=visibility_fraction(s.start,m.box(0),s.boxes)
   endpoints=m.points if isinstance(m,ScheduledMover) else np.array([m.centre-m.amplitude,m.centre+m.amplitude])
   expanded=s.boxes+np.array([-m.half,m.half])
   static_hit=any(swept_collision(a,b,expanded,0.) for a,b in zip(endpoints[:-1],endpoints[1:]))
   valid=conflict and not static_hit and (visibility<=.25 if family=='varied_reveal' else visibility>=.5)
   if not valid:invalid.append(dict(backend=backend,family=family,seed=seed,conflict=conflict,visibility=visibility,actor_static_collision=static_hit))
   n+=1
   if family=="varied_reveal":references.append(s.reference_reveal_distance_m)
 summary.append(dict(backend=backend,episodes=n,nominal_conflicts=n-sum(x['backend']==backend for x in invalid)))
spread=max(references)-min(references);assert spread>=.5
result=dict(passed=not invalid,summary=summary,invalid=invalid,reference_reveal_distance_spread_m=spread);atomic_json(r/'scenario_validation.json',result);print(result);assert not invalid
