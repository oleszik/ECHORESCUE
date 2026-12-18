"""Independent provisional-risk instances for the preserved refuge planner."""
from .room_provisional_navigation import ProvisionalAgent
from .room_provisional_wall_safety import WallProvisionalShield
class WallProvisionalAgent(ProvisionalAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=WallProvisionalShield(self.sensor_view)
