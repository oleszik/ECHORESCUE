import numpy as np
from types import SimpleNamespace
from echorescue_nav.geometry import directions,raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.room_provisional_wall_safety import WallProvisionalShield as ProvisionalShield
seed=36009000001;scene=layout(seed);boxes=np.array(scene['boxes']);centre=np.array([1.7,5.,2.]);pipe=SensorPipeline(seed,3);rays=np.vstack([directions(128,13),[0,0,1],[0,0,-1]])
e=SimpleNamespace(prediction_acceleration=3.,frame=None,sensor_age=0.,estimated_pos=centre);g=ProvisionalShield(e)
for i in range(120):
 stamp=i*.1;p=centre+[.15*np.sin(stamp*.4),.35*np.sin(stamp*.3),0.];rot=yaw_rotation(scene['yaw']+.15*np.sin(stamp*.2));e.estimated_pos=pipe.estimate(p,stamp);e.frame=pipe.scan(stamp,e.estimated_pos,rays,raycast(p,rays@rot.T,boxes),rot,np.zeros(3));e.sensor_age=stamp-e.frame.stamp;g.observe(np.zeros(3))
 if i in [16,26,70]:
  hit=(e.frame.ranges>.1)&(e.frame.ranges<9.9);pts=e.frame.position+e.frame.offset+e.frame.rays[hit]*e.frame.ranges[hit,None];part=pts[(abs(pts[:,0]-2.9)<.1)&(pts[:,1]>8.)&(pts[:,2]>.65)&(pts[:,2]<3.35)];yy=np.sort(part[:,1]);print('SAMPLE',i,'points',len(part),'Y range',None if not len(part) else np.ptp(yy),'gaps',np.diff(yy)[np.diff(yy)>.35]);print('FRAME',i);print('spans',[(a,round(v,3),round(lo,2),round(hi,2)) for a,v,lo,hi,t in g.provisional_bank.extra_segments]);print('planes',[(k,len(v),round(v[-1]-v[0],2)) for k,v in g.provisional_bank.planes.items()])
  for s in g.provisional_bank.states:
   if s.visible and (s.anchor is None or s.moving) and len(s.history)>1 and s.history[-1][0]-s.history[0][0]>=1.5:
    xy=np.array([v[1] for v in s.history]);times=np.array([v[0] for v in s.history]);times-=times.mean();v=np.sum(times[:,None]*(xy-xy.mean(0)),0)/float(times@times)
    print('centre',np.round(s.centre,3),'half',np.round(s.half,3),'spanXY',np.round(np.ptp(xy,0),3),'velocity',np.round(v,3),'moving',s.moving,'history',len(s.history))
