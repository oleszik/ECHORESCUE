"""V6 temporal map, LiDAR-only compact-object tracks and independent safety."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import linear_sum_assignment
from .robust_sensing import RegisteredPlanner,RobustAgent,valid_frame,MAX_AGE

@dataclass
class Track:
    centre:np.ndarray
    half:np.ndarray
    velocity:np.ndarray
    stamp:float
    count:int=1

class MotionTracker:
    """Compact vertical clusters; static planar backgrounds are excluded by span.

    No simulator labels, model poses, boxes or trajectories are accepted.
    """
    def __init__(self):self.tracks=[];self.last_stamp=None;self.max_speed=.65;self.planes=[]
    def update(self,frame):
        if not valid_frame(frame) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):return
        self.last_stamp=frame.stamp
        valid=(frame.ranges>.05)&(frame.ranges<9.95)&np.isfinite(frame.ranges)
        points=frame.position+frame.offset+frame.rays[valid]*frame.ranges[valid,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        # Collapse vertical duplicates before XY connected components.
        if len(points):
            _,indices=np.unique(np.floor(points/.15).astype(int),axis=0,return_index=True);points=points[indices]
        # Persistent long axis-aligned surfaces are static-plane evidence.
        # This suppresses apparent wall motion caused by changing visibility.
        self.planes=[p for p in self.planes if frame.stamp-p[2]<3.]
        for axis in (0,1):
            if not len(points):continue
            bins=np.floor(points[:,axis]/.2).astype(int)
            for b in np.unique(bins):
                q=points[bins==b]
                if len(q)>=6 and np.ptp(q[:,1-axis])>2.2:
                    value=float(np.median(q[:,axis]));self.planes.append((axis,value,frame.stamp))
        # Keep a bounded recent plane cache.
        self.planes=self.planes[-80:]
        groups=[]
        if len(points)>=3:
            parent=np.arange(len(points))
            def root(i):
                while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
                return i
            for a,b in cKDTree(points[:,:2]).query_pairs(.90):
                ra,rb=root(a),root(b)
                if ra!=rb:parent[ra]=rb
            labels=np.array([root(i) for i in range(len(points))])
            for label in np.unique(labels):
                p=points[labels==label]
                if len(p)<3:continue
                lo,hi=p.min(0),p.max(0)
                if max(hi[:2]-lo[:2])>1.9:continue
                centre=(hi+lo)/2;half=np.maximum((hi-lo)/2,[.20,.20,.4])
                groups.append((centre,half))
        old=[t for t in self.tracks if frame.stamp-t.stamp<.8];used=set();new=[]
        if old and groups:
            costs=np.array([[np.linalg.norm(t.centre[:2]-c[:2]) for c,h in groups] for t in old])
            for i,j in zip(*linear_sum_assignment(costs)):
                t=old[i];c,h=groups[j];dt=frame.stamp-t.stamp
                if costs[i,j]>.6+self.max_speed*dt:continue
                v=np.clip((c-t.centre)/max(dt,.05),-.8,.8);v[2]=0
                v=.55*t.velocity+.45*v
                new.append(Track(c,h,v,frame.stamp,t.count+1));used.add(j);old[i]=None
        for j,(c,h) in enumerate(groups):
            if j not in used:new.append(Track(c,h,np.zeros(3),frame.stamp))
        new.extend(t for t in old if t is not None)
        self.tracks=new
    def is_static(self,track):
        return any(track.half[a]<=.25 and abs(track.centre[a]-v)<.24 for a,v,stamp in self.planes)
    def point_velocities(self,points,position):
        velocities=np.zeros_like(points)
        for t in self.tracks:
            if self.is_static(t):continue
            inside=np.all(np.abs(points[:,:2]-t.centre[:2])<t.half[:2]+.3,axis=1)
            if t.count>=3:velocities[inside]=t.velocity
            else:velocities[inside]=0
        return velocities

class TemporalPlanner(RegisteredPlanner):
    def __init__(self):
        super().__init__();self.hit_time=np.full(tuple(self.shape),-np.inf);self.tracker=MotionTracker();self.now=0.;self.cleared=0
    def update(self,position,rays,ranges,rotation=None,sensor_offset=None):
        f=self.frame
        if not valid_frame(f) or (self.last_stamp is not None and f.stamp<=self.last_stamp):return
        self.now=max(self.now,f.stamp);old=self.occupied.copy()
        self.occupied[self.hit_time<f.stamp-3.]=False
        origin=f.position+f.offset;valid=np.isfinite(f.ranges)&(f.ranges>.05);r=f.rays[valid];d=np.clip(f.ranges[valid],0,10)
        samples=np.arange(0,10,self.res)
        free=origin+r[:,None,:]*np.minimum(samples[None,:,None],np.maximum(0,d-.35)[:,None,None])
        cells=self.cell(free.reshape(-1,3));self.seen[tuple(cells.T)]=True;self.occupied[tuple(cells.T)]=False
        hit=origin+r[d<9.95]*d[d<9.95,None];hit=hit[np.all((hit>.2)&(hit<self.size-.2),axis=1)]
        if len(hit):
            cells=self.cell(hit);self.occupied[tuple(cells.T)]=True;self.hit_time[tuple(cells.T)]=f.stamp
        self.cleared+=int(np.count_nonzero(old&~self.occupied));self.last_stamp=f.stamp;self.map_updates+=1;self.tracker.update(f)
    def waypoint(self,position,goal,rays,ranges,rotation=None,sensor_offset=None):
        self.update(position,rays,ranges,rotation,sensor_offset)
        return super().waypoint(position,goal,rays,ranges,rotation,sensor_offset)
    def blocked(self,position):
        grid=super().blocked(position)
        for t in self.tracker.tracks:
            if self.tracker.is_static(t) or t.count<3 or np.linalg.norm(t.velocity)<.12 or self.now-t.stamp>.7:continue
            for future in (.4,):
                centre=t.centre+t.velocity*(self.now-t.stamp+future);half=t.half+np.array([.75,.75,.65])
                lo,hi=self.cell(centre-half),self.cell(centre+half);grid[lo[0]:hi[0]+1,lo[1]:hi[1]+1,lo[2]:hi[2]+1]=True
        return grid

class DynamicAgent(RobustAgent):
    def __init__(self,model):
        super().__init__(model)
        from .dynamic_structure import StructuralTemporalPlanner
        self.planner=StructuralTemporalPlanner()
    def act(self,obs,position,goal,frame,age):
        if frame is not None:self.planner.now=frame.stamp+max(0,age)
        return super().act(obs,position,goal,frame,age)

class DynamicShield:
    """Independent tracker and 1.2 s velocity rollout; never reads the route/map."""
    def __init__(self,env):
        self.env=env;self.tracker=MotionTracker();self.brakes=0;self.escapes=0;self.unavoidable=0;self.last_command=np.zeros(3);self.last_clearance=np.inf
    def filter(self,command,velocity,ranges=None,rays=None,age=0.):
        e=self.env;f=e.frame;v=np.asarray(velocity,float);command=np.asarray(command,float)
        if (not valid_frame(f) or not np.isfinite(e.sensor_age) or e.sensor_age<0 or e.sensor_age>MAX_AGE or not np.all(np.isfinite(e.estimated_pos)) or not np.all(np.isfinite(v)) or not np.all(np.isfinite(command))):
            self.brakes+=1;self.last_command=np.zeros(3);return self.last_command.copy(),True
        self.tracker.update(f)
        valid=(f.ranges>.05)&(f.ranges<9.95)&np.isfinite(f.ranges)
        world=f.position+f.offset+f.rays[valid]*f.ranges[valid,None]
        motion=self.tracker.point_velocities(world,e.estimated_pos)
        points=world-e.estimated_pos+motion*e.sensor_age
        command=np.clip(command,-.5,.5);n=np.linalg.norm(command)
        if n>.5:command*=.5/n
        clearance=.66+.15*min(e.sensor_age,.35)
        def score(commands):
            p=np.zeros((len(commands),3));vel=np.tile(v,(len(commands),1));minimum=np.full(len(commands),np.inf)
            for i in range(12):
                vel+=np.clip((commands*1.5-vel)/.35,-getattr(e,'prediction_acceleration',3.),getattr(e,'prediction_acceleration',3.))*.1;p+=vel*.1
                if len(points):
                    delta=p[:,None,:]-points[None,:,:]-motion[None,:,:]*((i+1)*.1)
                    distance=np.linalg.norm(delta,axis=2)
                    minimum=np.minimum(minimum,distance.min(1))
                # Compact returns are treated as vertical collision columns, not
                # isolated dots that could be dodged between elevation beams.
                for track in self.tracker.tracks:
                    if self.tracker.is_static(track) or f.stamp-track.stamp>.7:continue
                    tv=track.velocity.copy()
                    if track.count<3:tv[:]=0
                    centre=track.centre[:2]+tv[:2]*(f.stamp-track.stamp+e.sensor_age+(i+1)*.1)
                    half=np.maximum(track.half[:2],[.45,.45])
                    gap=np.maximum(np.abs(p[:,:2]+e.estimated_pos[:2]-centre)-half,0)
                    minimum=np.minimum(minimum,np.linalg.norm(gap,axis=1))
                xyz=p+e.estimated_pos
                margin=np.minimum(xyz-[.1,.1,.1],[9.9,9.9,3.9]-xyz).min(1)
                minimum=np.minimum(minimum,margin)
            return minimum
        initial=score(command[None])[0]
        if initial>=clearance:self.last_command=command;self.last_clearance=initial;return command,False
        candidates=[np.zeros(3),np.clip(-v/1.5,-.5,.5)]
        for a in np.arange(8)*np.pi/4:
            for speed in (.25,.5):candidates.append([np.cos(a)*speed,np.sin(a)*speed,0.])
        candidates.extend([[0,0,.35],[0,0,-.35],command*.5]);candidates=np.asarray(candidates)
        minimum=score(candidates);valid=minimum>=clearance
        if valid.any():
            preference=np.sum(candidates*command,axis=1)-.12*np.linalg.norm(candidates-command,axis=1)+.06*np.minimum(minimum,1.5)
            preference[~valid]=-np.inf;index=int(np.argmax(preference))
        else:self.unavoidable+=1;index=int(np.argmax(minimum))
        result=candidates[index];self.last_clearance=float(minimum[index]);self.last_command=result.copy()
        if np.linalg.norm(result)<.05:self.brakes+=1
        else:self.escapes+=1
        return result,True
