"""Measure bounded select work on the retained failure, keeping all risks."""
import argparse,json,time,platform
from types import SimpleNamespace
from pathlib import Path
import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_admission_safety import AdmissionShield
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
s=json.loads(Path('experiments/room_timed_development_1/first_failure_snapshot.json').read_text());f=MotionForecast(s['position'],s['now'],np.array(s['points']),[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in s['risks']],[(q['stamp'],np.array(q['points'])) for q in s['hazards']],s['acceleration'])
rows=[]
for repeat in range(10):
 g=AdmissionShield(SimpleNamespace(proposed_control_plan=None));g.forecast=f;g.engine=AdmissionForecast(f);g.cap=.5
 start=time.perf_counter();g.select(s['requested'],s['velocity']);elapsed=time.perf_counter()-start
 rows.append(dict(repeat=repeat,wall_seconds=elapsed,certified=g.certified,admission_kind=g.admission_kind,bound_m=g.last_clearance,programmes_checked=g.programmes_checked))
result=dict(host=platform.platform(),scope='Saved CPU first-failure state, no fabricated refuge history, select only, concurrent local simulation workload; not a worst-case deadline guarantee',control_interval_seconds=.1,measurements=rows);a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
