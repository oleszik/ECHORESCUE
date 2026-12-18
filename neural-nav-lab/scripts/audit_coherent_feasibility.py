"""Development postmortem: retain the first uncertified forecast and search it.
The frozen controller is unmodified. This diagnostic stops before actuating the
captured command; it supplies no physical/mission qualification outcome.
"""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.training import atomic_json
from echorescue_nav.mission_audit import verify_frozen

class Captured(Exception):pass

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--seed',type=int,default=34010000001);ap.add_argument('--min-step',type=int,default=0);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=True)
 if (a.output/'identity.json').exists():raise RuntimeError('Use a new diagnostic directory')
 protocol=json.loads(Path('experiments/room_coherent_holdout_1/protocol.json').read_text());sources=dict(protocol['source_sha256']);name='scripts/audit_coherent_feasibility.py';sources[name]=hashlib.sha256(Path(name).read_bytes()).hexdigest()
 assert all(hashlib.sha256(Path(n).read_bytes()).hexdigest()==h for n,h in sources.items())
 atomic_json(a.output/'identity.json',dict(seed=a.seed,min_step=a.min_step,source_sha256=sources,model_sha256=verify_frozen()['model_sha256'],scope='Development first-infeasible-state postmortem; dense commands use only retained forecast and measured velocity; no actual command changed, no outcome replaced, no qualification'))
 for n in sources:
  dest=a.output/'source_snapshot'/n;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(Path(n).read_bytes())
 import torch
 from stable_baselines3 import PPO
 from echorescue_nav.qualified_model import selected_card
 from echorescue_nav.room_uncertain_world import make_env
 from echorescue_nav.room_refuge_hybrid_control import install
 import echorescue_nav.room_coherent as mission
 torch.set_num_threads(1);directory,_=selected_card();model=PPO.load(directory/'model.zip',device='cpu')
 original=mission.RefugeShield
 class DiagnosticGuard(original):
  def select(self,command,velocity):
   result=super().select(command,velocity)
   if self.env.steps>=a.min_step and self.forecast is not None and np.isfinite(self.last_clearance) and not self.certified:
    f=self.forecast;az,el=np.meshgrid(np.arange(72)*2*np.pi/72,np.linspace(-np.pi/2,np.pi/2,13));rays=np.c_[np.cos(el.ravel())*np.cos(az.ravel()),np.cos(el.ravel())*np.sin(az.ravel()),np.sin(el.ravel())]
    commands=np.vstack([np.zeros((1,3)),np.asarray(command).reshape(1,3),self.last_command.reshape(1,3)]+[min(speed,self.cap)*rays for speed in [.05,.1,.15,.25,.35,.5]])
    commands=np.unique(np.round(commands,12),axis=0);bounds,_,end=f.rollout(commands,velocity);best=int(np.argmax(bounds))
    snapshot=dict(position=f.position.tolist(),now=f.now,relative_static_points=f.points.tolist(),velocity=np.asarray(velocity).tolist(),acceleration=f.acceleration,unknown_speed=f.unknown_speed,tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained) for q in f.tracks],hazards=[dict(stamp=t,points=p.tolist()) for t,p in f.hazards])
    first_step_upper=(float('inf') if not len(f.points) else float(np.linalg.norm(f.points,axis=1).min()+.1*np.linalg.norm(velocity)+np.sqrt(3)*f.acceleration*.01))
    summary=dict(first_step_static_clearance_upper_m=first_step_upper,all_commands_fail_first_step=(first_step_upper<.65),seed=a.seed,control_step=self.env.steps,frame_stamp=self.env.frame.stamp,sensor_age_s=self.env.sensor_age,cap=self.cap,requested_command=np.asarray(command).tolist(),issued_command=self.last_command.tolist(),original_bound_m=float(self.last_clearance),dense_commands=len(commands),dense_certified_commands=int(np.count_nonzero(bounds>=.65)),dense_nominal_commands=int(np.count_nonzero(bounds>=.75)),best_command=commands[best].tolist(),best_bound_m=float(bounds[best]),best_endpoint=end[best].tolist(),guard_3d_search_found_feasible=bool(bounds[best]>=.65))
    atomic_json(a.output/'snapshot.json',snapshot);atomic_json(a.output/'verdict.json',summary);print(json.dumps(summary),flush=True);raise Captured
   return result
 mission.RefugeShield=DiagnosticGuard;env=make_env();install(env,'cpu')
 try:
  row=mission.execute(env,model,a.seed,True)
  atomic_json(a.output/'verdict.json',dict(captured=False,scope='No uncertified finite forecast encountered',completed_mission=row['passed']))
 except Captured:pass
 finally:env.close()
if __name__=='__main__':main()
