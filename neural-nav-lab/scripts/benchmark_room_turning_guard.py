"""Local guard timing on a saved failure state; not a real-time guarantee."""
import argparse,json,time,platform
from types import SimpleNamespace
from pathlib import Path
import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_timed_safety import TimedShield
from echorescue_nav.room_turning_safety import TurningShield
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
s=json.loads(Path('experiments/room_timed_development_1/first_failure_snapshot.json').read_text());f=MotionForecast(s['position'],s['now'],np.array(s['points']),[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in s['risks']],[(q['stamp'],np.array(q['points'])) for q in s['hazards']],s['acceleration'])
rows=[]
for cls in [TimedShield,TurningShield]:
 for repeat in range(3):
  g=cls(SimpleNamespace(proposed_control_plan=None));g.forecast=f;g.cap=.5
  start=time.perf_counter();g.select(s['requested'],s['velocity']);elapsed=time.perf_counter()-start
  rows.append(dict(controller=cls.__name__,repeat=repeat,wall_seconds=elapsed,certified=g.certified,bound_m=g.last_clearance,turning_programmes_checked=getattr(g,'turning_programmes_checked',0)))
result=dict(host=platform.platform(),scope='Saved CPU development failure state, concurrent simulation workload; not a real-time guarantee',control_interval_seconds=.1,measurements=rows);a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
