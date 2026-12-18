"""Identical observation-pause planner with an independently accelerated guard."""
from .room_pause_navigation import PauseAgent
from .room_fast_safety import FastStrictFaceShield
class FastPauseAgent(PauseAgent):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.advisory=FastStrictFaceShield(self.sensor_view)
