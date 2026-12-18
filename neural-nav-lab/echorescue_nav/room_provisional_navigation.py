"""Preserved refuge planner using independent provisional obstacle hypotheses."""
from .room_reserve_navigation import ReserveAgent
from .room_provisional_safety import ProvisionalShield
class ProvisionalAgent(ReserveAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=ProvisionalShield(self.sensor_view)
