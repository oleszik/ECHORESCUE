"""Preserved refuge planner using independent provisional observation states."""
from .room_provisional_navigation import ProvisionalAgent
from .room_provisional_jitter_safety import JitterProvisionalShield
class JitterProvisionalAgent(ProvisionalAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=JitterProvisionalShield(self.sensor_view)
