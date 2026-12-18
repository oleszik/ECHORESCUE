"""Preserved refuge planner with independent object-owned surface references."""
from .room_background_navigation import BackgroundAgent
from .room_background_patches_safety import PatchBackgroundShield
class PatchBackgroundAgent(BackgroundAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=PatchBackgroundShield(self.sensor_view)
