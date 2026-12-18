"""Preserved refuge planner with independent object-owned surface references."""
from .room_background_navigation import BackgroundAgent
from .room_face_strict_safety import StrictFaceBackgroundShield
class StrictFaceBackgroundAgent(BackgroundAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=StrictFaceBackgroundShield(self.sensor_view)
