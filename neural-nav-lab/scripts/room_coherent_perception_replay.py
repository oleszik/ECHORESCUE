"""Development-only scan replay, not flight evidence or fresh qualification.

Truth is used to synthesize noisy scans and score detections after guard calls.
The guard receives only ScanFrame, estimated pose, sensor age and zero command.
"""
import collections,hashlib,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.geometry import directions,raycast,swept_collision
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.room_coherent_safety import RoomCoherentShield
from echorescue_nav.dynamic_scenes import Mover
from echorescue_nav.training import atomic_json

def main():
 output=Path('experiments/room_coherent_perception_replay_2');output.mkdir(parents=True,exist_ok=True)
 names=['echorescue_nav/room_coherent_safety.py','echorescue_nav/room_motion_forecast.py','echorescue_nav/room_surface_safety.py','echorescue_nav/room_surface_tracking.py','echorescue_nav/robust_sensing.py','echorescue_nav/room_traffic_world.py','scripts/room_coherent_perception_replay.py']
 identity=dict(source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in names},scope='Retained frozen perception regression scenes, not untouched for updated stack; no flight dynamics or mission qualification',seeds=list(range(36009000000,36009000004)),frames=120,dt=.1)
 names+=['echorescue_nav/geometry.py','echorescue_nav/dynamic_scenes.py','echorescue_nav/room_uncertain_tracking.py','echorescue_nav/room_clutter_world.py']
 identity['source_sha256']={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in names}
 ip=output/'identity.json'
 if ip.exists():assert json.loads(ip.read_text())==identity,'Use a new diagnostic directory for changed sources'
 atomic_json(ip,identity)
 for n in names:
  dest=output/'source_snapshot'/n;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(Path(n).read_bytes())
 results=[]
 for seed in identity['seeds']:
  scene=layout(seed);static=np.array(scene['boxes']);movers=[Mover.from_dict(m) for m in scene['movers']]
  # First-room scene is a negative control; middle-room scans cover occupants.
  for zone,centre in [('first_room',np.array([1.7,5.,2.])),('middle_room',np.array([4.75,5.,2.]))]:
   for moving in [False,True]:
    pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
    env=SimpleNamespace(prediction_acceleration=3.,sensor_age=0.,estimated_pos=centre.copy(),frame=None);guard=RoomCoherentShield(env);counts=collections.Counter();records=[]
    for i in range(identity['frames']):
     stamp=i*.1;pos=centre+np.array([.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.])
     assert not swept_collision(pos,pos,static,.22),'Diagnostic camera trajectory intersects static geometry'
     rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2));world=rays@rot.T
     boxes=np.concatenate([static,[m.box(stamp) for m in movers]]) if moving else static
     estimate=pipe.estimate(pos,stamp);ranges=raycast(pos,world,boxes)
     env.frame=pipe.scan(stamp,estimate,rays,ranges,rot,np.zeros(3));env.estimated_pos=estimate;env.sensor_age=stamp-env.frame.stamp
     guard.filter(np.zeros(3),np.zeros(3))
     # Evaluate raw hazard points against every possible true body position
     # over their retained 0.7s history, allowing 0.20m registration margin.
     hazards=[(t,p) for t,p in guard.cloud_hazards if stamp-t<=.7];tp=fp=0
     for t,points in hazards:
      matched=np.zeros(len(points),bool)
      if moving:
       for m in movers:
        box=m.box(t);matched|=np.all((points>=box[0]-.20)&(points<=box[1]+.20),axis=1)
      tp+=int(matched.sum());fp+=int((~matched).sum())
     # Visible body returns at the actual delayed scan timestamp (noise-free
     # ray ownership; >=3 rays makes this a limited visibility-based score).
     f=env.frame;actual=f.position-pipe.offset_at(f.stamp);base=raycast(actual,f.rays,static);visible=[]
     if moving:
      for m in movers:
       d=raycast(actual,f.rays,[m.box(f.stamp)]);visible.append(int(np.count_nonzero((d<base-.02)&(d<9.9))))
     detected=guard.confirmed_count+guard.uncertain_count>0 or bool(hazards)
     counts['scans']+=1;counts['raw_hazard_scans']+=int(bool(hazards));counts['confirmed_track_scans']+=int(guard.confirmed_count>0);counts['uncertain_track_scans']+=int(guard.uncertain_count>0);counts['raw_hazard_point_true']+=tp;counts['raw_hazard_point_false']+=fp
     if any(n>=3 for n in visible):counts['visible_actor_scans']+=1;counts['visible_actor_scans_with_any_risk']+=int(detected)
     records.append(dict(step=i,stamp=stamp,raw_hazard_sets=len(hazards),raw_hazard_points_true=tp,raw_hazard_points_false=fp,confirmed=guard.confirmed_count,uncertain=guard.uncertain_count,visible_actor_ray_counts=visible))
    row=dict(seed=seed,zone=zone,occupants=moving,**dict(counts),cloud_approach_events=guard.cloud_approach_events)
    results.append(row);atomic_json(output/f'{seed}-{zone}-{int(moving)}.json',dict(summary=row,frames=records));print(json.dumps(row),flush=True)
 atomic_json(output/'summary.json',dict(identity=identity,cases=results,limitations='Any-risk detection is not object recall/association accuracy; point matching margin and retained points limit precision interpretation. Scans are correlated. No physical commands executed.'))
 static=[c for c in results if not c['occupants']];positive=[c for c in results if c['occupants'] and c['zone']=='middle_room']
 verdict=dict(complete=len(results)==16,static_scans=sum(c['scans'] for c in static),static_confirmed_scans=sum(c.get('confirmed_track_scans',0) for c in static),static_hazard_scans=sum(c.get('raw_hazard_scans',0) for c in static),positive_sequences_with_matched_hazards=sum(c.get('raw_hazard_point_true',0)>0 for c in positive),positive_sequences=len(positive));verdict['passed']=verdict['complete'] and verdict['static_confirmed_scans']==0 and verdict['static_hazard_scans']==0 and verdict['positive_sequences_with_matched_hazards']==len(positive);atomic_json(output/'verdict.json',verdict);print(json.dumps(verdict),flush=True)
if __name__=='__main__':main()
