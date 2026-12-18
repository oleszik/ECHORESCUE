"""Use motion-fit coherence to distinguish sampling jitter from translation."""
from .room_provisional_angular_safety import AngularProvisionalShield
from .room_provisional_jitter_tracking import JitterTemporalBank
class JitterProvisionalShield(AngularProvisionalShield):
    def __init__(self,env):
        super().__init__(env);self.provisional_bank=JitterTemporalBank()
