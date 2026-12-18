"""Record measured motion-evidence availability before the first refusal."""
import argparse,json
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.qualified_model import selected_card
from echorescue_nav.room_uncertain_world import make_env
from echorescue_nav.room_refuge_hybrid_control import install
from echorescue_nav.room_reserve import execute
from echorescue_nav.room_reserve_safety import ReserveShield
class Captured(Exception):pass
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(exist_ok=True,parents=True)
torch.set_num_threads(1);directory,_=selected_card();model=PPO.load(directory/'model.zip',device='cpu');env=make_env();install(env,'cpu');original=ReserveShield.select;rows=[]
def select(g,command,velocity):
 answer=original(g,command,velocity)
 if g.env is not env or g.forecast is None:return answer
 f=g.forecast;novel=g.tracker.evidence.novel
 rows.append(dict(step=env.steps+1,now=f.now,position=f.position.tolist(),novel_points=novel.tolist(),minimum_novel_range_m=None if not len(novel) else float(np.linalg.norm(novel-f.position,axis=1).min()),risk_count=len(f.tracks),raw_hazard_sets=len(f.hazards),tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),stamp=q.stamp,count=q.count,surface_motion=bool(getattr(q,'surface_motion',False)),velocity=q.velocity.tolist()) for q in g.tracker.tracks]))
 if not g.certified and g.cap:
  (a.output/'observations.json').write_text(json.dumps(rows,indent=2)+'\n');print(json.dumps(dict(first_refusal=env.steps+1,records=len(rows))),flush=True);raise Captured()
 return answer
ReserveShield.select=select
try:execute(env,model,34010000000,False)
except Captured:pass
finally:ReserveShield.select=original;env.close()
