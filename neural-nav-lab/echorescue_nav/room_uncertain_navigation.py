"""Independent navigation tracker using the same denser-scan segmentation."""
from .room_refuge_hybrid_navigation import HybridRefugeAgent
from .room_uncertain_tracking import GapAwareTracker

class UncertainAgent(HybridRefugeAgent):
    def __init__(self,model,acceleration=3.,task=None):
        super().__init__(model,acceleration,task)
        self.planner.tracker=GapAwareTracker()
