"""Retain static-control centroid histories; truth only selects negative scenes."""
import argparse,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.geometry import directions,raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.room_provisional_settled_safety import SettledProvisionalShield
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();rows=[]
for seed in range(36009000000,36009000004):
 scene=layout(seed);boxes=np.array(scene['boxes']);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
 for zone,centre in [('first_room',np.array([1.7,5.,2.])),('middle_room',np.array([4.75,5.,2.]))]:
  pipe=SensorPipeline(seed,3);e=SimpleNamespace(prediction_acceleration=3.,frame=None,sensor_age=0.,estimated_pos=centre);g=SettledProvisionalShield(e)
  for i in range(120):
   stamp=i*.1;p=centre+[.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.];rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2));e.estimated_pos=pipe.estimate(p,stamp);e.frame=pipe.scan(stamp,e.estimated_pos,rays,raycast(p,rays@rot.T,boxes),rot,np.zeros(3));e.sensor_age=stamp-e.frame.stamp;g.observe(np.zeros(3))
   for s in g.provisional_bank.states:
    if not s.visible or (s.anchor is not None and not s.moving) or len(s.history)<2 or s.history[-1][0]-s.history[0][0]<1.5-1e-8:continue
    xy=np.array([v[1] for v in s.history]);times=np.array([v[0] for v in s.history]);tc=times-times.mean();pc=xy-xy.mean(0);v=np.sum(tc[:,None]*pc,0)/float(tc@tc);variance=float(np.sum(pc**2));fit=1-float(np.sum((pc-tc[:,None]*v)**2))/max(variance,1e-9)
    rows.append(dict(seed=seed,zone=zone,step=i,centre=s.centre.tolist(),moving=s.moving,span=float(np.linalg.norm(np.ptp(xy,0))),robust_span=float(np.linalg.norm(np.quantile(xy,.9,axis=0)-np.quantile(xy,.1,axis=0))),speed=float(np.linalg.norm(v)),fit_r_squared=fit,history=[[float(t),p.tolist()] for t,p in s.history]))
a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(dict(scope='Static-only development negative controls; centroid-feature diagnostics, no flight evidence',cases=rows),indent=2)+'\n')
print(json.dumps(dict(records=len(rows),max_span=max((r['span'] for r in rows),default=0),max_robust_span=max((r['robust_span'] for r in rows),default=0),max_speed=max((r['speed'] for r in rows),default=0),high_speed_cases=[{k:v for k,v in r.items() if k!='history'} for r in rows if r['speed']>.08]),indent=2))
