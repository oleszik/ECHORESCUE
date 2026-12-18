"""Save measured sensor history at the frozen candidate's first CPU refusal."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.qualified_model import selected_card
from echorescue_nav.mission_audit import verify_frozen
from echorescue_nav.room_uncertain_world import make_env
from echorescue_nav.room_refuge_hybrid_control import install
from echorescue_nav.room_provisional_robust import execute
from echorescue_nav.room_provisional_robust_safety import RobustProvisionalShield
class Captured(Exception):pass
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(exist_ok=True,parents=True)
verify_frozen();torch.set_num_threads(1);directory,_=selected_card();model=PPO.load(directory/'model.zip',device='cpu');env=make_env();install(env,'cpu');original=RobustProvisionalShield.select;records=[]
def select(g,command,velocity):
 answer=original(g,command,velocity)
 if g.env is not env:return answer
 f=env.frame
 records.append(dict(step=env.steps+1,sensor_age=env.sensor_age,estimated_position=env.estimated_pos.tolist(),velocity=np.asarray(velocity).tolist(),requested=np.asarray(command).tolist(),frame=dict(stamp=f.stamp,position=f.position.tolist(),offset=f.offset.tolist(),rays=f.rays.tolist(),ranges=f.ranges.tolist()),certified=g.certified,provisional=[dict(centre=q.centre.tolist(),half=q.half.tolist(),stamp=q.stamp,retained=bool(q.retained)) for q in g.provisional_hypotheses]))
 if not g.certified and g.cap:
  candidate=Path('experiments/room_provisional_development_2/candidate.json')
  report=dict(scope='Measured CPU replay; stops before executing the first failed action; no simulator geometry or actor identities in controller inputs',seed=34010000000,candidate_sha256=hashlib.sha256(candidate.read_bytes()).hexdigest(),captured_control_step=env.steps+1,records=records)
  (a.output/'observations.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(captured_control_step=env.steps+1,records=len(records))),flush=True);raise Captured()
 return answer
RobustProvisionalShield.select=select
try:execute(env,model,34010000000,False)
except Captured:pass
finally:RobustProvisionalShield.select=original;env.close()
