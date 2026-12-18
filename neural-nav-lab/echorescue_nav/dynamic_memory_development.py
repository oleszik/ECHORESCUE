"""Development-only route hysteresis; occupied cells always remain impassable."""
import heapq,time
import numpy as np
from scipy.ndimage import distance_transform_edt
from .dynamic_gap_tracking import GapAwarePlanner,GapAwareAgent

class RouteMemoryPlanner(GapAwarePlanner):
    def plan(self,position,goal,grid):
        begun=time.monotonic();start=tuple(self.cell(position));end=tuple(self.cell(goal))
        if grid[end]:self.path=[];return
        penalty=np.zeros(tuple(self.shape))
        if self.path:
            mask=np.ones(tuple(self.shape),bool);cells=self.cell(np.array(self.path));mask[tuple(cells.T)]=False
            penalty=np.minimum(distance_transform_edt(mask)*self.res,2.)*.5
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
                self.path=[self.point(x) for x in path[::-1]]+[np.asarray(goal)];break
            for move in moves:
                nxt=tuple(c[i]+move[i] for i in range(3))
                if any(nxt[i]<0 or nxt[i]>=self.shape[i] for i in range(3)) or grid[nxt]:continue
                ng=g+(2.5 if move[2] else 1.)*(1. if self.seen[nxt] else 1.25)*(1.+penalty[nxt])
                if ng<cost.get(nxt,float('inf')):
                    cost[nxt]=ng;parent[nxt]=c;heapq.heappush(queue,(ng+h(nxt),ng,nxt))
        else:self.path=[]
        self.replans+=1;self.last_plan_time=time.monotonic()-begun
class RouteMemoryAgent(GapAwareAgent):
    def __init__(self,model):super().__init__(model);self.planner=RouteMemoryPlanner()
