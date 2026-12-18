"""Preserved refuge planner with independent measured-background memory."""
from .room_provisional_robust_navigation import RobustProvisionalAgent
from .room_background_safety import BackgroundShield
class BackgroundAgent(RobustProvisionalAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=BackgroundShield(self.sensor_view)
