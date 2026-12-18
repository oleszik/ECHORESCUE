"""Sensor-only voxel memory and optimistic A*. No simulator geometry inputs."""
import heapq
import itertools
import time
import numpy as np


class VoxelPlanner:
    def __init__(self,resolution=.25,clearance=.65,size=(10.,10.,4.)):
        self.res=float(resolution);self.size=np.asarray(size);self.shape=np.ceil(self.size/self.res).astype(int)
        self.occupied=np.zeros(tuple(self.shape),bool);self.seen=np.zeros_like(self.occupied)
        axes=[(np.arange(n)+.5)*self.res for n in self.shape]
        centres=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1)
        self.boundary=np.any((centres<.55)|(centres>self.size-.55),axis=-1)
        offsets=np.array(list(itertools.product(range(-3,4),repeat=3)))
        self.offsets=offsets[np.linalg.norm(offsets*self.res,axis=1)<=clearance+.10]
        self.path=[];self.tick=0;self.replans=0;self.last_plan_time=0.;self.map_updates=0
    def cell(self,p):return np.clip(np.floor(np.asarray(p)/self.res).astype(int),0,self.shape-1)
    def point(self,c):return (np.asarray(c)+.5)*self.res
    def update(self,position,rays,ranges,rotation=None,sensor_offset=None):
        p=np.asarray(position,dtype=float);rays=np.asarray(rays,dtype=float);ranges=np.asarray(ranges,dtype=float)
        if rotation is not None:rays=rays@np.asarray(rotation).T
        if sensor_offset is not None:p=p+np.asarray(sensor_offset)
        valid=np.isfinite(ranges)&(ranges>.05)&np.all(np.isfinite(rays),axis=1)
        rays,ranges=rays[valid],np.clip(ranges[valid],0,10)
        fractions=np.arange(0,10,self.res)
        free=p+rays[:,None,:]*np.minimum(fractions[None,:,None],ranges[:,None,None])
        cells=self.cell(free.reshape(-1,3));self.seen[tuple(cells.T)]=True
        hit=p+rays[ranges<9.95]*ranges[ranges<9.95,None]
        hit=hit[np.all((hit>.2)&(hit<self.size-.2),axis=1)]
        if len(hit):
            cells=self.cell(hit);self.occupied[tuple(cells.T)]=True
        self.map_updates+=1
    def blocked(self,position):
        grid=self.boundary.copy();hits=np.argwhere(self.occupied)
        if len(hits):
            inflated=(hits[:,None,:]+self.offsets[None,:,:]).reshape(-1,3)
            valid=np.all((inflated>=0)&(inflated<self.shape),axis=1);inflated=inflated[valid]
            grid[tuple(inflated.T)]=True
        # The currently occupied vehicle volume is observed free by localization.
        c=self.cell(position)
        for d in ((0,0,0),(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)):
            q=c+d
            if np.all((q>=0)&(q<self.shape)) and not self.boundary[tuple(q)]:grid[tuple(q)]=False
        return grid
    def line_free(self,a,b,grid):
        n=max(2,int(np.linalg.norm(np.asarray(b)-a)/self.res*3)+1)
        cells=self.cell(np.linspace(a,b,n));return not np.any(grid[tuple(cells.T)])
    def plan(self,position,goal,grid):
        started=time.monotonic();start=tuple(self.cell(position));end=tuple(self.cell(goal))
        if grid[end]:self.path=[];return
        def h(c):
            d=np.abs(np.asarray(c)-end);return float(d[0]+d[1]+2.5*d[2])
        queue=[(h(start),0.,start)];cost={start:0.};parent={}
        moves=((1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1))
        while queue:
            _,g,c=heapq.heappop(queue)
            if g>cost[c]+1e-9:continue
            if c==end:
                path=[c]
                while path[-1]!=start:path.append(parent[path[-1]])
                self.path=[self.point(x) for x in path[::-1]]+[np.asarray(goal)]
                break
            for move in moves:
                nxt=tuple(c[i]+move[i] for i in range(3))
                if any(nxt[i]<0 or nxt[i]>=self.shape[i] for i in range(3)) or grid[nxt]:continue
                step=(2.5 if move[2] else 1.)*(1. if self.seen[nxt] else 1.25)
                ng=g+step
                if ng<cost.get(nxt,float('inf')):
                    cost[nxt]=ng;parent[nxt]=c;heapq.heappush(queue,(ng+h(nxt),ng,nxt))
        else:self.path=[]
        self.replans+=1;self.last_plan_time=time.monotonic()-started
    def waypoint(self,position,goal,rays,ranges,rotation=None,sensor_offset=None):
        self.tick+=1
        if self.tick==1 or self.tick%5==0:self.update(position,rays,ranges,rotation,sensor_offset)
        grid=self.blocked(position)
        while self.path and np.linalg.norm(self.path[0]-position)<.4:self.path.pop(0)
        if not self.path or self.tick%10==0 or not self.line_free(position,self.path[0],grid):self.plan(position,goal,grid)
        if not self.path:return np.asarray(position).copy()
        target=self.path[0]
        for p in self.path:
            if np.linalg.norm(p-position)>1.4:break
            if self.line_free(position,p,grid):target=p
            else:break
        if np.linalg.norm(goal-position)<1.4 and self.line_free(position,goal,grid):target=np.asarray(goal)
        return target.copy()


class PlannedAgent:
    def __init__(self,model):self.model=model;self.planner=VoxelPlanner()
    def act(self,observation,position,goal,rays,ranges,rotation=None,sensor_offset=None,age=0.):
        if (not np.all(np.isfinite(position)) or not np.all(np.isfinite(goal)) or
            not np.isfinite(age) or age<0 or age>.25 or
            np.count_nonzero(np.isfinite(ranges)&(np.asarray(ranges)>.05))<8):
            return np.zeros(3)
        target=self.planner.waypoint(position,goal,rays,ranges,rotation,sensor_offset)
        if np.linalg.norm(target-position)<.05:return np.zeros(3)
        local=np.array(observation,copy=True);local[:3]=np.clip((target-position)/10,-1,1)
        if self.model is None:
            # Diagnostic baseline, never labelled a learned model.
            return np.clip(1.2*(target-position)-.4*observation[3:6]*2,-1,1)
        action,_=self.model.predict(local,deterministic=True)
        return action
