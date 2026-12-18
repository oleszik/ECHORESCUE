"""Read-only V9 evaluator: post-gap track acquisition and visible rapid turns."""
import numpy as np
from .reveal_evidence import ReacquisitionAudit
from .stress_scenes import visibility_fraction
class ContinuousEvidence(ReacquisitionAudit):
    def __init__(self):super().__init__();self.turns=0;self.visible_turns=0;self.post_gap_turns=0;self.closest=np.inf
    def update(self,env,info,t,actor_position):
        super().update(env,info,t,actor_position)
        count=info['actual_rapid_reversals'];new=count-self.turns;self.turns=count
        if new<=0:return
        native=isinstance(env.scene,dict);m=env.movers[0] if native else env.scene.movers[0];boxes=np.array(env.scene['boxes']) if native else env.scene.boxes
        visibility=visibility_fraction(env.pos,np.array([actor_position-m.half,actor_position+m.half]),boxes)
        if visibility>=.5:
            self.visible_turns+=new;self.closest=min(self.closest,float(np.linalg.norm(env.pos-actor_position)))
            if info['completed_reocclusions']>=1:self.post_gap_turns+=new
    def serial(self):return dict(**super().serial(),visible_rapid_reversals=self.visible_turns,post_gap_visible_reversals=self.post_gap_turns,min_visible_reversal_distance_m=None if not np.isfinite(self.closest) else self.closest)
