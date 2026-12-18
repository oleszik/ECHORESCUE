"""Gap-aware static evidence: a plane does not make traffic inside its gaps static."""
import numpy as np
import heapq,time
from .dynamic_sensing import MotionTracker,DynamicShield,DynamicAgent
from .dynamic_structure import StructuralTemporalPlanner
from .robust_sensing import valid_frame,MAX_AGE
from .mapping import VoxelPlanner

class GapAwareTracker(MotionTracker):
    def __init__(self):super().__init__();self.segments=[]
    def update(self,frame):
        if not valid_frame(frame) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):return
        # Confirmed static spans persist; later short views must not make walls move.
        existing=self.segments.copy()
        valid=(frame.ranges>.05)&(frame.ranges<9.95)&np.isfinite(frame.ranges)
        points=frame.position+frame.offset+frame.rays[valid]*frame.ranges[valid,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        for axis in (0,1):
            if not len(points):continue
            bins=np.floor(points[:,axis]/.2).astype(int)
            for b in np.unique(bins):
                q=points[bins==b]
                if len(q)<6:continue
                tangent=1-axis;q=q[np.argsort(q[:,tangent])]
                for part in np.split(q,np.flatnonzero(np.diff(q[:,tangent])>1.)+1):
                    if len(part)>=6 and np.ptp(part[:,tangent])>1.6:
                        self.segments.append((axis,float(np.median(part[:,axis])),float(part[:,tangent].min()),float(part[:,tangent].max()),frame.stamp))
        merged=[]
        for axis,value,lo,hi,stamp in self.segments:
            for index,(a,v,l,h,t) in enumerate(merged):
                if a==axis and abs(v-value)<.15 and max(l,lo)<=min(h,hi)+.5:
                    merged[index]=(a,(v+value)/2,min(l,lo),max(h,hi),max(t,stamp));break
            else:merged.append((axis,value,lo,hi,stamp))
        self.segments=merged[-80:]
        super().update(frame)
        for track in self.tracks:
            if track.stamp!=frame.stamp:continue
            local=points[np.all(np.abs(points[:,:2]-track.centre[:2])<=track.half[:2]+.1,axis=1)]
            if len(local):track.observed_half=np.max(np.abs(local-track.centre),axis=0)
            track.sensor_origin=(frame.position+frame.offset).copy()
    def is_static(self,track):
        return any(track.half[a]<=.25 and abs(track.centre[a]-v)<.24 and track.centre[1-a]-track.half[1-a]>=lo-.3 and track.centre[1-a]+track.half[1-a]<=hi+.3 for a,v,lo,hi,t in self.segments)

def collision_envelope(track,observer):
    # Measured surface bounds; do not turn an unknown hidden volume into a wall.
    raw=np.asarray(getattr(track,'observed_half',track.half))[:2]
    return track.centre[:2].copy(),np.maximum(raw,.05)+.05

class GapAwarePlanner(StructuralTemporalPlanner):
    def __init__(self):super().__init__();self.tracker=GapAwareTracker();self.waiting_for_route=False;self.dynamic_risk=np.zeros(tuple(self.shape),np.float32)
    def blocked(self,position):
        grid=VoxelPlanner.blocked(self,position);self.dynamic_risk=np.zeros(tuple(self.shape),np.float32)
        for track in self.tracker.tracks:
            if self.tracker.is_static(track) or track.count<3 or self.now-track.stamp>.7:continue
            initial,half=collision_envelope(track,position);half=half+.70
            current=initial+track.velocity[:2]*(self.now-track.stamp)
            lo=self.cell([current[0]-half[0],current[1]-half[1],0]);hi=self.cell([current[0]+half[0],current[1]+half[1],4])
            grid[lo[0]:hi[0]+1,lo[1]:hi[1]+1,:]=True
            if np.linalg.norm(track.velocity)<.12:continue
            for future in (.4,1.2,2.):
                centre=initial+track.velocity[:2]*(self.now-track.stamp+future)
                lo=self.cell([centre[0]-half[0],centre[1]-half[1],0]);hi=self.cell([centre[0]+half[0],centre[1]+half[1],4])
                self.dynamic_risk[lo[0]:hi[0]+1,lo[1]:hi[1]+1,:]=1.
        # Future occupancy is a routing cost, not a wall around the current drone.
        c=self.cell(position)
        for d in ((0,0,0),(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)):
            q=c+d
            if np.all((q>=0)&(q<self.shape)) and not self.boundary[tuple(q)]:grid[tuple(q)]=False
        return grid
    def waypoint(self,position,goal,rays,ranges,rotation=None,sensor_offset=None):
        self.tick+=1;self.update(position,rays,ranges,rotation,sensor_offset);grid=self.blocked(position)
        while self.path and np.linalg.norm(self.path[0]-position)<.4 and (len(self.path)>1 or not self.waiting_for_route):self.path.pop(0)
        if not self.path or self.tick%10==0 or not self.line_free(position,self.path[0],grid):self.plan(position,goal,grid)
        if not self.path:return np.asarray(position).copy()
        target=self.path[0]
        for point in self.path:
            if np.linalg.norm(point-position)>1.4:break
            if self.line_free(position,point,grid):target=point
            else:break
        if np.linalg.norm(goal-position)<1.4 and self.line_free(position,goal,grid):target=np.asarray(goal)
        return target.copy()
    def plan(self,position,goal,grid):
        started=time.monotonic();start=tuple(self.cell(position));end=tuple(self.cell(goal))
        def h(c):
            d=np.abs(np.asarray(c)-end);return float(d[0]+d[1]+2.5*d[2])
        def progress(c):
            d=np.asarray(c)-end;return float(np.linalg.norm(d[:2])+2.5*abs(d[2]))
        queue=[(h(start),0.,start)];cost={start:0.};parent={};best=start;best_key=(progress(start),0.);found=False
        moves=((1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1))
        while queue:
            _,g,c=heapq.heappop(queue)
            if g>cost[c]+1e-9:continue
            key=(progress(c),g)
            if key<best_key:best,best_key=c,key
            if c==end:best=c;found=True;break
            for move in moves:
                nxt=tuple(c[i]+move[i] for i in range(3))
                if any(nxt[i]<0 or nxt[i]>=self.shape[i] for i in range(3)) or grid[nxt]:continue
                ng=g+(2.5 if move[2] else 1.)*(1. if self.seen[nxt] else 1.25)*(1.+3.*self.dynamic_risk[nxt])
                if ng<cost.get(nxt,float('inf')):
                    cost[nxt]=ng;parent[nxt]=c;heapq.heappush(queue,(ng+h(nxt),ng,nxt))
        path=[best]
        while path[-1]!=start:path.append(parent[path[-1]])
        self.path=[self.point(c) for c in path[::-1]]
        if found:self.path.append(np.asarray(goal))
        self.waiting_for_route=not found;self.replans+=1;self.last_plan_time=time.monotonic()-started

class GapAwareAgent(DynamicAgent):
    def __init__(self,model):super().__init__(model);self.planner=GapAwarePlanner()
class GapAwareShield(DynamicShield):
    def __init__(self,env):super().__init__(env);self.tracker=GapAwareTracker()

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
        threats=[t for t in self.tracker.tracks if t.count>=3 and not self.tracker.is_static(t) and np.linalg.norm(t.centre[:2]-e.estimated_pos[:2])<3. and np.linalg.norm(t.velocity[:2])>.12 and np.dot(t.centre[:2]-e.estimated_pos[:2],t.velocity[:2])<-.05]
        horizon_steps=20 if threats else 12
        def score(commands):
            p=np.zeros((len(commands),3));vel=np.tile(v,(len(commands),1));minimum=np.full(len(commands),np.inf)
            for i in range(horizon_steps):
                vel+=np.clip((commands*1.5-vel)/.35,-getattr(e,'prediction_acceleration',3.),getattr(e,'prediction_acceleration',3.))*.1;p+=vel*.1
                if len(points):
                    delta=p[:,None,:]-points[None,:,:]-motion[None,:,:]*((i+1)*.1)
                    distance=np.linalg.norm(delta,axis=2)
                    minimum=np.minimum(minimum,distance.min(1))
                # Only compact non-static returns are projected as vertical
                # columns. Large static surfaces retain full 3D clearance.
                if len(points):
                    compact=np.zeros(len(points),bool)
                    for track in self.tracker.tracks:
                        if self.tracker.is_static(track):continue
                        compact|=np.all(np.abs(world[:,:2]-track.centre[:2])<track.half[:2]+.2,axis=1)
                    if compact.any():
                        minimum=np.minimum(minimum,np.linalg.norm(delta[:,compact,:2],axis=2).min(1))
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
            if threats:
                threat=min(threats,key=lambda t:np.linalg.norm(t.centre[:2]-e.estimated_pos[:2]))
                side=np.array([-threat.velocity[1],threat.velocity[0],0.])
                if np.dot(side[:2],e.estimated_pos[:2]-threat.centre[:2])<0:side=-side
                side*=.5/max(np.linalg.norm(side),1e-9)
                best=float(np.max(minimum[valid]));valid &= minimum>=min(best,clearance+.1)
                preference=np.sum(candidates*side,axis=1)-.1*np.linalg.norm(candidates-side,axis=1)+.04*np.minimum(minimum,1.5)
            preference[~valid]=-np.inf;index=int(np.argmax(preference))
        else:self.unavoidable+=1;index=int(np.argmax(minimum))
        result=candidates[index];self.last_clearance=float(minimum[index]);self.last_command=result.copy()
        if np.linalg.norm(result)<.05:self.brakes+=1
        else:self.escapes+=1
        return result,True
