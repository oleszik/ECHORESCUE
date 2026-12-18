"""Preserved refuge planner with independent object-owned surface references."""
from .room_background_navigation import BackgroundAgent
from .room_face_safety import FaceBackgroundShield
class FaceBackgroundAgent(BackgroundAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task);self.advisory=FaceBackgroundShield(self.sensor_view)
