"""Read-only dynamic tracking display; forecasts come from LiDAR, never actor poses."""
import numpy as np
from .robust_view import RobustFlightView,ObservedRegisteredPlanner
from .training import atomic_json

class ObservedTemporalPlanner(ObservedRegisteredPlanner):
    @property
    def now(self):return self.delegate.now
    @now.setter
    def now(self,value):self.delegate.now=value

class DynamicFlightView(RobustFlightView):
    def __init__(self,agent,path):
        self.agent=agent;self.output=path;self.path=path.with_name(path.stem+'_base.json');self.sequence=0;self.latest=None
        agent.planner=ObservedTemporalPlanner(agent.planner)
    def publish(self,env,rotation,offset,trail,episode,family,info=None):
        s=super().publish(env,rotation,offset,trail,episode,family,info);planner=self.agent.planner;lines=[];tracks=[]
        for track in planner.tracker.tracks:
            if track.count<3 or planner.tracker.is_static(track) or planner.now-track.stamp>.8:continue
            if np.linalg.norm(track.velocity)<.12:continue
            p=track.centre+track.velocity*(planner.now-track.stamp);q=p+track.velocity*1.2
            lines.extend([p.tolist(),q.tolist()]);tracks.append(dict(position=p.tolist(),velocity=track.velocity.tolist(),forecast=q.tolist()))
        s.update(dynamic=True,stale_limit_s=.35,motion_prediction=lines,motion_tracks=tracks,brakes=env.shield.brakes,avoidances=env.shield.escapes,cleared_voxels=planner.cleared)
        atomic_json(self.output,s);self.latest=s;return s
    def restarting(self):
        super().restarting()
        import json
        s=json.loads(self.path.read_text());s.update(dynamic=True,motion_prediction=[],motion_tracks=[]);atomic_json(self.output,s)
