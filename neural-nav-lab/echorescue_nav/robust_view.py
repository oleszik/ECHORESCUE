"""Observer for drifted, delayed perception; no changes to the controller."""
from types import SimpleNamespace
import numpy as np
from .flight_view import FlightView,ObservedPlanner
from .robust_sensing import compensated_cloud

class ObservedRegisteredPlanner(ObservedPlanner):
    @property
    def frame(self):return self.delegate.frame
    @frame.setter
    def frame(self,value):self.delegate.frame=value

class RobustFlightView(FlightView):
    def __init__(self,agent,path):
        self.agent=agent;self.path=path;self.sequence=0;self.latest=None
        agent.planner=ObservedRegisteredPlanner(agent.planner)
    def publish(self,env,rotation,offset,trail,episode,family,info=None):
        rays,ranges=compensated_cloud(env.frame,env.estimated_pos)
        proxy=SimpleNamespace(dense_rays=rays@rotation,dense_ranges=ranges,pos=env.estimated_pos,goal=env.goal,sensor_offset=np.zeros(3))
        return super().publish(proxy,rotation,np.zeros(3),trail,episode,family,info)
