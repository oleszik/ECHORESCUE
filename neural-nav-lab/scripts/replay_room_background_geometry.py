"""Replay saved sensor/control inputs; never claim this is a physical flight."""
import argparse,json,hashlib
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_provisional_robust_safety import RobustProvisionalShield
from echorescue_nav.room_background_geometry_safety import GeometryBackgroundShield as BackgroundShield
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
source=Path('results/room-provisional/refusal-observation-replay-1/observations.json');saved=json.loads(source.read_text());trace=json.loads(Path('results/room-provisional/robust-cpu-1/mission-results.json').read_text())[0]['control_trace']
envs=[SimpleNamespace(prediction_acceleration=3.,frame=None,sensor_age=0.,estimated_pos=np.zeros(3),proposed_control_plan=None) for _ in range(2)];guards=[RobustProvisionalShield(envs[0]),BackgroundShield(envs[1])];rows=[]
for row,t in zip(saved['records'],trace):
 stats=[]
 for e,g in zip(envs,guards):
  e.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in row['frame'].items()});e.estimated_pos=np.array(row['estimated_position']);e.sensor_age=row['sensor_age'];e.proposed_control_plan=np.array(t['selected_control_plan'])
  g.filter(row['requested'],row['velocity']);stats.append(dict(certified=g.certified,bound_m=g.last_clearance,provisional=g.provisional_count,background_cells=len(g.background.cells) if hasattr(g,'background') else 0,suppressed=getattr(g,'background_suppressed',[])))
 if all(g.forecast is not None for g in guards):assert np.array_equal(guards[0].forecast.points,guards[1].forecast.points),'Static collision points changed'
 rows.append(dict(step=row['step'],baseline=stats[0],candidate=stats[1]))
result=dict(source_code_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path('echorescue_nav/room_background_memory.py'),Path('echorescue_nav/room_background_safety.py'),Path('echorescue_nav/room_background_patches_safety.py'),Path('echorescue_nav/room_background_surfaces_memory.py'),Path('echorescue_nav/room_background_surfaces_safety.py'),Path('echorescue_nav/room_background_geometry_safety.py'),Path(__file__)]},scope='Same saved sensor, ego-state and requested commands; original selected programmes supplied as untrusted proposals. No physical dynamics or mission qualification.',source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),frames=len(rows),baseline_uncertified_steps=[r['step'] for r in rows if not r['baseline']['certified']],candidate_uncertified_steps=[r['step'] for r in rows if not r['candidate']['certified']],rows=rows)
a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
for r in rows:print(r['step'],r['baseline']['provisional'],r['candidate']['provisional'],r['candidate']['background_cells'],len(r['candidate']['suppressed']),r['candidate']['certified'])
