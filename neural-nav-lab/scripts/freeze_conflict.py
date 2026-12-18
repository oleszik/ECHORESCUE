"""Freeze V11 before cold paired evaluation, retaining all development failures."""
import hashlib,json,shutil
from pathlib import Path
from echorescue_nav.training import atomic_json
from echorescue_nav.conflict_scenes import make_scene,FAMILIES
from echorescue_nav.dynamic_scenes import moving_collision
from echorescue_nav.geometry import swept_collision
import numpy as np
p=Path('experiments/conflict_v11');p.mkdir(parents=True,exist_ok=True)
if (p/'frozen.json').exists():raise RuntimeError('Already frozen; never overwrite after looking at cold results')
base=json.loads(Path('models/planner_ppo_v10/candidate.json').read_text());names=set(base['source_sha256'])|{str(x) for x in Path('echorescue_nav').glob('conflict*.py')}|{'scripts/eval_conflict.py','scripts/physical_conflict.py','CONFLICT_V11.md'}
for n in names:
 q=p/'source_snapshot'/n;q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(n,q)
checks=[]
for f in FAMILIES:
 for backend,start,count in [('cpu',18100000000,30),('native',18110000000,5)]:
  for seed in range(start,start+count):
   s=make_scene(f,seed);conflict=any(moving_collision(s.start+(s.goal-s.start)*min(t*.75/7.6,1),s.start+(s.goal-s.start)*min((t+.1)*.75/7.6,1),s.movers,t,t+.1) for t in np.arange(0,10,.1))
   clear=all(not swept_collision(m.position(t),m.position(t),s.boxes,float(max(m.half[:2]))) for m in s.movers for t in np.linspace(0,120,1201))
   assert conflict and clear,(f,seed);checks.append(dict(backend=backend,family=f,seed=seed,nominal_conflict=conflict,actor_static_clear=clear))
atomic_json(p/'scenario_validation.json',dict(passed=True,rows=checks))
model='models/planner_ppo_v10/model.zip';atomic_json(p/'frozen.json',dict(status='frozen_before_cold_evaluation',model=model,model_sha256=hashlib.sha256(Path(model).read_bytes()).hexdigest(),source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in sorted(names)},cpu_seed=18100000000,cpu_count=30,native_seed=18110000000,native_count=5,gate=dict(overall_goal_fraction=.95,family_goal_fraction=.9,collisions=0,min_clearance_m=.1,max_native_path_error_m=.15),scenario_count=len(checks)))
print('Frozen',len(names),'sources;',len(checks),'validated scenes')
