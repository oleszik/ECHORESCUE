"""Freeze the finite Simulation Release 1.0 candidate before cold evaluation."""
import json,hashlib,shutil
from pathlib import Path
import numpy as np
from echorescue_nav.evasive_audit import verify_frozen as verify_v14
from echorescue_nav.mission_env import PROFILES
from echorescue_nav.conflict_scenes import make_scene as near_scene
from echorescue_nav.dynamic_scenes import make_scene as moving_scene,moving_collision
from echorescue_nav.geometry import swept_collision
from echorescue_nav.training import atomic_json
root=Path.cwd();b=root/'experiments/simulation_release_1';b.mkdir(parents=True,exist_ok=True)
if (b/'frozen.json').exists():raise RuntimeError('Release candidate already frozen; never overwrite a tested cohort')
base=verify_v14();cpu={p:dict(seed=s,count=PROFILES[p][2],families=list(PROFILES[p][1])) for p,s in [('static',24000000000),('v6',24010000000),('v7',24020000000),('v8',24030000000),('v9',24040000000),('near',24050000000)]}
native={}
for f in PROFILES['near'][1]:native['near_'+f]=dict(profile='near',family=f,seed=24100000000,count=20)
for f in ['doorway','double_crossing']:native['v6_'+f]=dict(profile='v6',family=f,seed=24110000000,count=10)
checks=[]
for key,c in native.items():
 for seed in range(c['seed'],c['seed']+c['count']):
  scene=(near_scene if c['profile']=='near' else moving_scene)(c['family'],seed)
  conflict=any(moving_collision(scene.start+(scene.goal-scene.start)*min(t*.75/7.6,1),scene.start+(scene.goal-scene.start)*min((t+.1)*.75/7.6,1),scene.movers,t,t+.1) for t in np.arange(0,10,.1))
  clear=all(not swept_collision(m.position(t),m.position(t),scene.boxes,float(max(m.half[:2]))) for m in scene.movers for t in np.linspace(0,120,1201))
  assert conflict and clear,(key,seed);checks.append(dict(group=key,seed=seed,nominal_conflict=conflict,actor_static_clear=clear))
names=set(base['source_sha256'])|{str(p.relative_to(root)) for p in (root/'echorescue_nav').glob('*.py')}|{str(p.relative_to(root)) for p in (root/'tests').glob('*.py')}|{'scripts/eval_mission.py','scripts/physical_mission.py','scripts/gazebo_mission_live.py','scripts/gazebo_qualified_live.py','RELEASE_TARGET.md','requirements.lock.txt','pyproject.toml'}
sha={n:hashlib.sha256((root/n).read_bytes()).hexdigest() for n in sorted(names)}
for n in names:
 p=b/'source_snapshot'/n;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/n,p)
atomic_json(b/'scenario_validation.json',dict(passed=True,rows=checks));atomic_json(b/'frozen.json',dict(status='frozen_before_release_holdout',model=base['model'],model_sha256=base['model_sha256'],source_sha256=sha,cpu=cpu,native=native,gates=dict(cpu_profile_goals=.95,cpu_family_goals=.9,native_group_goals=.95,native_family_goals=.9,collisions=0,min_body_clearance_m=.1,max_actor_path_error_m=.15,max_arrival_drift_m=.3,max_arrival_speed_m_s=.2),cpu_expected=560,native_expected=80));print('Frozen release',len(sha),'files; 80 native worlds independently validated')
