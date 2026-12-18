"""Bounded refuge-admission planner with early retreat reserve."""
from .room_admission_navigation import AdmissionAgent
from .room_reserve_safety import ReserveShield
class ReserveAgent(AdmissionAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=ReserveShield(self.sensor_view)
    def act(self,*args,**kwargs):
        self.search_nodes=0
        return super().act(*args,**kwargs)
