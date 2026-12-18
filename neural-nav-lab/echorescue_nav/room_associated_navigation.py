"""Same conservative planner, with separately instanced evidence association."""
from .room_coherent_navigation import CoherentAgent
from .room_associated_safety import AssociatedShield

class AssociatedAgent(CoherentAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task)
        self.advisory=AssociatedShield(self.sensor_view)
