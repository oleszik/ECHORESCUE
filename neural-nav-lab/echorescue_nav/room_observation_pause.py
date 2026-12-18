"""Bounded observation requests; only a separate certificate permits a pause."""
from collections import OrderedDict
import numpy as np

class ObservationPause:
    duration=1.2
    def __init__(self):
        self.visited=OrderedDict();self.started=None;self.until=-np.inf
        self.status='idle';self.requested=False
    def request(self,now,position,ambiguous):
        self.requested=False
        if self.started is not None and now>=self.until-1e-8:
            self.started=None;self.status='completed'
        key=tuple(np.floor(np.asarray(position)/[1.,1.,.5]).astype(int))
        if self.started is None and ambiguous and key not in self.visited:
            self.visited[key]=float(now)
            while len(self.visited)>64:self.visited.popitem(last=False)
            self.started=float(now);self.until=float(now+self.duration)
        if self.started is not None:
            self.requested=True;self.status='requested'
        return self.requested
    def witness(self):
        return dict(requested=self.requested,status=self.status,started=self.started,
                    until=None if self.started is None else self.until,
                    visited_regions=len(self.visited))
