"""World-only validation of every predeclared V9 CPU/native holdout scene."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.continuous_scenes import FAMILIES,make_scene,VelocityActor
from echorescue_nav.stress_scenes import visibility_fraction
from echorescue_nav.dynamic_scenes import moving_collision
from echorescue_nav.geometry import swept_collision
from echorescue_nav.training import atomic_json
r=Path('runs/continuous_v9');p=json.loads((r/'protocol.json').read_text());invalid=[];summary=[]
for backend in ['cpu','native']:
 first=p[f'final_{backend}_seed'];count=p[f'final_{backend}_count_per_family'];n=0
 for f in FAMILIES:
  for seed in range(first,first+count):
   s=make_scene(f,seed);m=s.movers[0];duration=np.linalg.norm(s.goal-s.start)/.75
   def reference(t):return s.start+(s.goal-s.start)*np.clip(t/duration,0,1)
   conflict=any(moving_collision(reference(t),reference(t+.1),s.movers,t,t+.1) for t in np.arange(0,duration,.1))
   times=np.sort(np.r_[m.times,(m.times[:-1]+m.times[1:])/2]);points=np.array([m.position(t) for t in times]);expanded=s.boxes+np.array([-m.half,m.half])
   hit=any(swept_collision(a,b,expanded,0.) for a,b in zip(points[:-1],points[1:]));visible=visibility_fraction(s.start,m.box(0),s.boxes)
   valid=conflict and not hit and visible>=.5
   if not valid:invalid.append(dict(backend=backend,family=f,seed=seed,conflict=conflict,actor_static_hit=hit,initial_visibility=visible))
   n+=1
 summary.append(dict(backend=backend,episodes=n))
result=dict(passed=not invalid,summary=summary,invalid=invalid);atomic_json(r/'scenario_validation.json',result);print(result);assert not invalid
