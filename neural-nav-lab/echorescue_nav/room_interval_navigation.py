"""Known-map profile; no sensor-only baseline behavior is overwritten."""
from .room_fast_navigation import FastPauseAgent
from .room_interval_safety import MappedShield
class MapPauseAgent(FastPauseAgent):
    def __init__(self,*args,static_prior,**kwargs):
        super().__init__(*args,**kwargs);self.advisory=MappedShield(self.sensor_view,static_prior)
