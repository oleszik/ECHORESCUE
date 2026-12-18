"""Permanent motion memory requires the inherited confirmed-motion test."""
from .room_provisional_safety import ProvisionalShield
from .room_provisional_stable_tracking import StableProvisionalBank
class StableProvisionalShield(ProvisionalShield):
    def __init__(self,env):
        super().__init__(env);self.provisional_bank=StableProvisionalBank()
