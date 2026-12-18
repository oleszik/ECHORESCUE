"""Same timed planner with an independently expanded turning-backup guard."""
from .room_timed_navigation import TimedAgent
from .room_turning_safety import TurningShield
class TurningAgent(TimedAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task)
        self.advisory=TurningShield(self.sensor_view)
