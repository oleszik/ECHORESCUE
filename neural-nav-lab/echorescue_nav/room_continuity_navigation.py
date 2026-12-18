"""Independent advisory instance for the stricter continuity contract."""
from .room_interval_navigation import MapPauseAgent
from .room_continuity_safety import ContinuityShield

class ContinuityAgent(MapPauseAgent):
    def __init__(self,*args,static_prior,**kwargs):
        super().__init__(*args,static_prior=static_prior,**kwargs);self.advisory=ContinuityShield(self.sensor_view,static_prior)
