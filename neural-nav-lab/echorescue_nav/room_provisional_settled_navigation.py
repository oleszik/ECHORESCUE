"""Refuge planner with independently tracked provisional compact obstacles."""
from .room_provisional_navigation import ProvisionalAgent
from .room_provisional_settled_safety import SettledProvisionalShield
class SettledProvisionalAgent(ProvisionalAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=SettledProvisionalShield(self.sensor_view)
