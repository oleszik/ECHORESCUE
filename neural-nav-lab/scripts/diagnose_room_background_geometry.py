"""Inspect object-owned reference evidence at the saved refusal."""
import json
from pathlib import Path
from types import SimpleNamespace
from collections import deque
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_background_geometry_safety import GeometryBackgroundShield as SurfaceBackgroundShield
root=Path('experiments/room_background_replay_fixture_1');rows=json.loads((root/'observations.json').read_text())['records'];plans=json.loads((root/'selected-plans.json').read_text())
e=SimpleNamespace(prediction_acceleration=3.,frame=None,sensor_age=0.,estimated_pos=np.zeros(3),proposed_control_plan=None);g=SurfaceBackgroundShield(e)
for r,plan in zip(rows,plans):
 e.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in r['frame'].items()});e.estimated_pos=np.array(r['estimated_position']);e.sensor_age=r['sensor_age'];e.proposed_control_plan=np.array(plan);g.filter(r['requested'],r['velocity'])
output=[]
for q in g.provisional_hypotheses:
 states=[s for s in g.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8];key=(float(q.stamp),tuple(float(v) for v in q.centre));p=g.background_patches.get(key,np.empty((0,3)));cutoff=e.frame.stamp-.05;ratio,ref=g.background.support(p,cutoff)
 old=g.background.free_frames;g.background.free_frames=deque();raw_ratio,raw_ref=g.background.support(p,cutoff);g.background.free_frames=old
 dist=[]
 if len(p) and g.background.tree is not None:dist=g.background.tree.query(p[:,:2])[0].tolist()
 output.append(dict(centre=q.centre.tolist(),stamp=q.stamp,raw_half=states[0].half.tolist(),suspected_motion=g.suspected_motion(states),structural=g.structural_surface(q,states,e.frame.stamp,p),cached_points=len(p),cached_patch=p.tolist(),support_fraction=ratio,support_without_free_veto=raw_ratio,reference_mature=ref,nearest_reference_distances=dist,nearby_wall_spans=[list(s) for s in g.provisional_bank.trusted_segments+g.provisional_bank.extra_segments if abs(s[1]-q.centre[s[0]])<.2]))
Path('results/room-background/startup-evidence-diagnostic.json').write_text(json.dumps(output,indent=2)+'\n');print(json.dumps(output,indent=2))
