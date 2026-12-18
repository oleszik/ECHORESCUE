"""Robust observed centroid span; inherited collision and motion risks remain."""
from .room_provisional_angular_safety import AngularProvisionalShield
from .room_provisional_robust_tracking import RobustTemporalBank
class RobustProvisionalShield(AngularProvisionalShield):
    def __init__(self,env):
        super().__init__(env);self.provisional_bank=RobustTemporalBank()
