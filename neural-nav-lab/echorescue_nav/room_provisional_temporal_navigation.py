"""Preserved refuge planner with independent temporal wall evidence."""
from .room_provisional_navigation import ProvisionalAgent
from .room_provisional_temporal_safety import TemporalProvisionalShield
class TemporalProvisionalAgent(ProvisionalAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=TemporalProvisionalShield(self.sensor_view)
