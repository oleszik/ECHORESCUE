"""Offline trace audit; no access to the executing safety/controller instances."""
import collections,json
from pathlib import Path
import numpy as np
from echorescue_nav.training import atomic_json

def audit(row):
 c=collections.Counter();n=len(row['control_trace'])
 for t in row['control_trace']:
  finite=np.isfinite(t['predicted_clearance_m']);low=finite and t['predicted_clearance_m']<.65-1e-8
  c['uncertified_finite_bounds']+=int(low and not t['clearance_certificate'])
  c['misreported_bounds']+=int(low and t['clearance_certificate'])
  c['zero_command_steps']+=int(np.linalg.norm(t['safe_command'])<1e-8)
  for key,source in [('confirmed_track_steps','confirmed_motion_tracks'),('uncertain_track_steps','uncertain_motion_tracks'),('retained_track_steps','retained_motion_tracks'),('raw_hazard_steps','unclassified_hazard_sets')]:c[key]+=int(t[source]>0)
  c['requested_speed_violations']+=int(np.linalg.norm(t['requested_command'])>t['requested_speed_cap']+1e-8)
 return dict(seed=row['seed'],backend=row['backend'],beacon_present=row['beacon_present'],steps=n,rooms=len(row['room_results']),returned=row['returned'],collision=row['collision'],qualified=row['passed'],unclassified_escapes=row['unclassified_escapes'],cloud_approach_events=row['cloud_approach_events'],**dict(c))
def main():
 root=Path('experiments/room_uncertain_holdout_1');rows=[]
 for p in root.glob('*/mission-results.json'):rows.extend(audit(r) for r in json.loads(p.read_text()))
 assert all(r['misreported_bounds']==0 for r in rows)
 atomic_json(root/'independent-trace-audit.json',dict(scope='Recorded bound arithmetic and intervention counts; these do not establish detector precision or physical safety.',cases=rows))
 print(json.dumps(dict(recorded=len(rows),misreported_bounds=sum(r['misreported_bounds'] for r in rows),uncertified_finite_bounds=sum(r['uncertified_finite_bounds'] for r in rows))))
if __name__=='__main__':main()
