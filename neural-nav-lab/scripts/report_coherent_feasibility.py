"""Offline evaluator postmortem; truth labels never enter either controller."""
import hashlib,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.training import atomic_json

def main():
 results=[]
 for folder in ['feasibility-diagnostic-1','collision-feasibility-1']:
  root=Path('results/room-coherent')/folder
  if not (root/'snapshot.json').exists():continue
  identity=json.loads((root/'identity.json').read_text());verdict=json.loads((root/'verdict.json').read_text());s=json.loads((root/'snapshot.json').read_text())
  for n,h in identity['source_sha256'].items():assert hashlib.sha256((root/'source_snapshot'/n).read_bytes()).hexdigest()==h,n
  assert hashlib.sha256(Path('echorescue_nav/room_motion_forecast.py').read_bytes()).hexdigest()==identity['source_sha256']['echorescue_nav/room_motion_forecast.py']
  tracks=[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in s['tracks']]
  point_distance=float(np.linalg.norm(s['relative_static_points'],axis=1).min())
  displacement_bound=.1*np.linalg.norm(s['velocity'])+np.sqrt(3)*s['acceleration']*.01
  upper=float(point_distance+displacement_bound)
  report=dict(run=folder,seed=identity['seed'],control_step=verdict['control_step'],dense_commands=verdict['dense_commands'],dense_certified_commands=verdict['dense_certified_commands'],best_sampled_bound_m=verdict['best_bound_m'],first_step_bound_upper_m=upper,all_constant_commands_fail_guard_margin=upper<.65,scope='Finite dense search alone does not prove continuous infeasibility. The first-step upper bound, when below 0.65m, applies to all commands under the recorded guard model; it does not prove physical collision unavoidable.')
  if folder=='feasibility-diagnostic-1':
   boxes=np.array(layout(identity['seed'])['boxes']);static=[]
   for i,q in enumerate(tracks):
    gap=np.linalg.norm(np.maximum(np.maximum(boxes[:,0]-q.centre,q.centre-boxes[:,1]),0),axis=1).min()
    if gap<.12:static.append(i)
   def model(t):return MotionForecast(s['position'],s['now'],np.array(s['relative_static_points']),t,[(h['stamp'],np.array(h['points'])) for h in s['hazards']],s['acceleration'],s['unknown_speed'])
   commands=np.array([[-.5,0,0],[0.,0.,0.]])
   before=model(tracks).rollout(commands,s['velocity'])[0];after=model([q for i,q in enumerate(tracks) if i not in static]).rollout(commands,s['velocity'])[0]
   report['evaluator_static_proxy_indices']=static;report['counterfactual_commands']=commands.tolist();report['original_bounds']=before.tolist();report['without_false_static_motion_proxy_bounds']=after.tolist();report['counterfactual_scope']='Truth-labeled diagnosis only; original static hit points and true-actor raw hazards retained. Deployed association uses measured boxes only.'
   atomic_json(root/'static-association-postmortem.json',report)
  results.append(report)
 atomic_json(Path('experiments/room_coherent_holdout_1/model-feasibility-postmortem.json'),dict(cases=results,derivation='For the nearest retained point, first-step distance is at most initial distance + 0.1*||v|| + sqrt(3)*a*0.1^2. The guard clips acceleration separately per axis. Its minimum over all constraints/times cannot exceed that first-step point distance.'))
 for r in results:print(json.dumps(r),flush=True)
if __name__=='__main__':main()
