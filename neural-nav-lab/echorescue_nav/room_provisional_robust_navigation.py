"""Preserved refuge planner with independent robust provisional observation states."""
from .room_provisional_navigation import ProvisionalAgent
from .room_provisional_robust_safety import RobustProvisionalShield
class RobustProvisionalAgent(ProvisionalAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=RobustProvisionalShield(self.sensor_view)
