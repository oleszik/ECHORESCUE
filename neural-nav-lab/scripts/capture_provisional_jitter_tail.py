import json
from pathlib import Path
captured=[]
import numpy as np
from types import SimpleNamespace
from echorescue_nav.geometry import directions,raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.room_provisional_jitter_safety import JitterProvisionalShield as ProvisionalShield
seed=36009000000;scene=layout(seed);boxes=np.array(scene['boxes']);centre=np.array([1.7,5.,2.]);pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
e=SimpleNamespace(prediction_acceleration=3.,frame=None,sensor_age=0.,estimated_pos=centre);g=ProvisionalShield(e)
for i in range(120):
 stamp=i*.1;p=centre+[.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.];rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2));e.estimated_pos=pipe.estimate(p,stamp);e.frame=pipe.scan(stamp,e.estimated_pos,rays,raycast(p,rays@rot.T,boxes),rot,np.zeros(3));e.sensor_age=stamp-e.frame.stamp;g.observe(np.zeros(3))
 if any(q.visible and q.observed_span>=1.5 for q in g.provisional_hypotheses):
  print('FRAME',i)
  for s in g.provisional_bank.states:
   if s.visible and (s.anchor is None or s.moving) and len(s.history)>1 and s.history[-1][0]-s.history[0][0]>=1.5:
    xy=np.array([v[1] for v in s.history]);times=np.array([v[0] for v in s.history]);times-=times.mean();v=np.sum(times[:,None]*(xy-xy.mean(0)),0)/float(times@times)
    captured.append(dict(seed=seed,zone='first_room',step=i,history=[[float(t),p.tolist()] for t,p in s.history],span=float(np.linalg.norm(np.ptp(xy,0))),robust_span=float(np.linalg.norm(np.quantile(xy,.9,axis=0)-np.quantile(xy,.1,axis=0))),speed=float(np.linalg.norm(v))))
    print('centre',np.round(s.centre,3),'half',np.round(s.half,3),'spanXY',np.round(np.ptp(xy,0),3),'velocity',np.round(v,3),'moving',s.moving,'history',len(s.history),'r2',1-np.sum((xy-xy.mean(0)-times[:,None]*v)**2)/max(np.sum((xy-xy.mean(0))**2),1e-9))

Path('results/room-provisional/static-centroid-diagnostic-2.json').write_text(json.dumps(dict(scope='Static-only measured tail centroid histories',cases=captured),indent=2)+'\n')
