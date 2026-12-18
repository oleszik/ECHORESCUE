"""Stop a development replay at its first uncertified actual-guard step.
Dense sequence sampling is diagnostic, not a proof of global infeasibility.
"""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.qualified_model import selected_card
from echorescue_nav.mission_audit import verify_frozen
from echorescue_nav.room_uncertain_world import make_env
from echorescue_nav.room_refuge_hybrid_control import install
from echorescue_nav.room_timed import execute
from echorescue_nav.room_timed_safety import TimedShield
from echorescue_nav.room_timed_forecast import TimedForecast,primitives

class Captured(Exception):pass

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--seed',type=int,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(exist_ok=True,parents=True)
 verify_frozen();torch.set_num_threads(1);directory,_=selected_card();model=PPO.load(directory/'model.zip',device='cpu');env=make_env();install(env,'cpu');original=TimedShield.select;report={}
 def select(g,command,velocity):
  answer=original(g,command,velocity)
  if g.env is not env or g.certified or g.forecast is None or g.cap==0:return answer
  f=g.forecast;engine=TimedForecast(f)
  snapshot=dict(position=f.position.tolist(),now=f.now,acceleration=f.acceleration,points=f.points.tolist(),velocity=np.asarray(velocity).tolist(),requested=np.asarray(command).tolist(),selected=g.selected_plan.tolist(),risks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained) for q in f.tracks],hazards=[dict(points=p.tolist(),stamp=stamp) for stamp,p in f.hazards])
  (a.output/'snapshot.json').write_text(json.dumps(snapshot,indent=2)+'\n')
  vectors=primitives(g.cap);best=-np.inf;best_plan=None;count=0;valid_count=0
  # Every pair of 79 directions, at five switch times, then six zero steps.
  for split in [1,3,6,9,11]:
   plans=np.zeros((len(vectors)**2,18,3));plans[:,:split]=np.repeat(vectors,len(vectors),axis=0)[:,None,:];plans[:,split:12]=np.tile(vectors,(len(vectors),1))[:,None,:]
   r=engine.evaluate(plans,velocity);valid=engine.valid(r,plans,g.cap);valid_count+=int(valid.sum());count+=len(plans);index=int(np.argmax(r.minimum))
   if r.minimum[index]>best:best=float(r.minimum[index]);best_plan=plans[index].tolist()
  report.update(seed=a.seed,first_uncertified_step=env.steps+1,recorded_guard_bound_m=g.last_clearance,best_sampled_bound_m=best,sampled_programmes=count,certified_sampled_programmes=valid_count,best_sampled_plan=best_plan,interpretation='Finite library sampling; no proof that every continuous control is infeasible.')
  (a.output/'diagnostic.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),flush=True);raise Captured()
 TimedShield.select=select
 try:execute(env,model,a.seed,True)
 except Captured:pass
 finally:TimedShield.select=original;env.close()
if __name__=='__main__':main()
