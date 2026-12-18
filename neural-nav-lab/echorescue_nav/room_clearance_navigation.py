"""Development route preference; independent admission rules are unchanged."""
import heapq
import time
import numpy as np
from scipy.ndimage import distance_transform_edt
from .room_timed_navigation import TimedRoutePlanner
from .room_interval_navigation import MapPauseAgent

class ClearancePlanner(TimedRoutePlanner):
    def plan(self,position,goal,grid):
        # Parent resolves the exact same <=0.4 m arrival region first.
        super().plan(position,goal,grid)
        if not self.path:return
        started=time.monotonic();endpoint=np.asarray(self.path[-1]).copy()
        start=tuple(self.cell(position));end=tuple(self.cell(endpoint))
        clearance=distance_transform_edt(~grid)*self.res
        def heuristic(c):
            d=np.abs(np.asarray(c)-end);return float(d[0]+d[1]+2.5*d[2])
        queue=[(heuristic(start),0.,start)];cost={start:0.};parent={}
        moves=((1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1))
        while queue:
            _,g,c=heapq.heappop(queue)
            if g>cost[c]+1e-9:continue
            if c==end:
                path=[c]
                while path[-1]!=start:path.append(parent[path[-1]])
                self.path=[self.point(x) for x in path[::-1]]+[endpoint]
                break
            for move in moves:
                nxt=tuple(c[i]+move[i] for i in range(3))
                if any(nxt[i]<0 or nxt[i]>=self.shape[i] for i in range(3)) or grid[nxt]:continue
                step=(2.5 if move[2] else 1.)*(1. if self.seen[nxt] else 1.25)
                ng=g+step*(1.+.5/max(clearance[nxt],self.res)**2)
                if ng<cost.get(nxt,float('inf')):
                    cost[nxt]=ng;parent[nxt]=c;heapq.heappush(queue,(ng+heuristic(nxt),ng,nxt))
        self.last_plan_time+=time.monotonic()-started

class ClearanceAgent(MapPauseAgent):
    def __init__(self,*args,task=None,**kwargs):
        # Executive supplies task as the third positional argument.
        actual_task=args[2] if len(args)>2 else task
        if len(args)>2:super().__init__(*args,**kwargs)
        else:super().__init__(*args,task=task,**kwargs)
        self.planner=ClearancePlanner(None if actual_task is None else actual_task['rooms'],None if actual_task is None else actual_task['doors'])
