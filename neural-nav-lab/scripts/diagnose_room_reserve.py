"""Capture first actual admission refusal and compare a denser fixed-state search."""
import argparse,json
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.qualified_model import selected_card
from echorescue_nav.mission_audit import verify_frozen
from echorescue_nav.room_uncertain_world import make_env
from echorescue_nav.room_refuge_hybrid_control import install
from echorescue_nav.room_reserve import execute
from echorescue_nav.room_reserve_safety import ReserveShield
from echorescue_nav.room_timed_forecast import primitives

class Captured(Exception):pass

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--seed',type=int,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(exist_ok=True,parents=True)
 verify_frozen();torch.set_num_threads(1);directory,_=selected_card();model=PPO.load(directory/'model.zip',device='cpu');env=make_env();install(env,'cpu');original=ReserveShield.select
 def select(g,command,velocity):
  answer=original(g,command,velocity)
  if g.env is not env or g.certified or g.forecast is None or g.cap==0:return answer
  f=g.forecast;engine=g.engine
  snapshot=dict(position=f.position.tolist(),now=f.now,acceleration=f.acceleration,points=f.points.tolist(),velocity=np.asarray(velocity).tolist(),requested=np.asarray(command).tolist(),selected=g.selected_plan.tolist(),risks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained) for q in f.tracks],hazards=[dict(points=p.tolist(),stamp=stamp) for stamp,p in f.hazards],anchor=None if g.anchor is None else g.anchor.tolist(),refuge_history=[p.tolist() for p in g.refuges],reserve_retreat=g.reserve_retreat)
  (a.output/'snapshot.json').write_text(json.dumps(snapshot,indent=2)+'\n')
  vectors=primitives(g.cap);best=-np.inf;max_reserve=-np.inf;count=0;valid_count=0;timed_count=0;portfolio_count=0;best_plan=None;history=np.array(g.refuges)
  for split in [1,3,6,9,11]:
   plans=np.zeros((len(vectors)**2,18,3));plans[:,:split]=np.repeat(vectors,len(vectors),axis=0)[:,None,:];plans[:,split:12]=np.tile(vectors,(len(vectors),1))[:,None,:]
   r=engine.evaluate(plans,velocity);timed=engine.valid(r,plans,g.cap);valid,reserve,error,kind=g.admission(r,plans);valid=g.reserve_mask(valid,plans);valid_count+=int(valid.sum());timed_count+=int(timed.sum());count+=len(plans)
   if len(history):
    errors=np.linalg.norm(r.positions[:,-1,None,:]-history[None,:,:],axis=2).min(1)
    portfolio=timed&(reserve>=.65)&(errors<=.3);portfolio_count+=int(portfolio.sum())
   max_reserve=max(max_reserve,float(np.max(reserve[timed])) if timed.any() else -np.inf)
   index=int(np.argmax(r.minimum))
   if r.minimum[index]>best:best=float(r.minimum[index]);best_plan=plans[index].tolist()
  report=dict(seed=a.seed,first_uncertified_step=env.steps+1,recorded_guard_bound_m=g.last_clearance,recorded_admission_reserve_m=g.admission_terminal_bound,active_anchor=snapshot['anchor'],retained_refuge_positions=len(history),sampled_programmes=count,timed_certified_programmes=timed_count,admitted_programmes=valid_count,return_to_any_retained_refuge_programmes=portfolio_count,best_sampled_timed_bound_m=best,maximum_extension_reserve_among_timed_valid_m=max_reserve,best_timed_plan=best_plan,interpretation='Finite library sampling, not global infeasibility proof; any-refuge diagnostic does not obey the single-anchor selection heuristic.')
  (a.output/'diagnostic.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),flush=True);raise Captured()
 ReserveShield.select=select
 try:execute(env,model,a.seed,False)
 except Captured:pass
 finally:ReserveShield.select=original;env.close()
if __name__=='__main__':main()
