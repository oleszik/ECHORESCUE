"""Development: give each recovery policy its own progress baseline."""
import numpy as np
from .dynamic_ensemble_development import EnsembleGapAgent
class PolicyProgressRecoveryAgent(EnsembleGapAgent):
    def act(self,obs,position,goal,frame,age):
        previous=self.model_index;action=super().act(obs,position,goal,frame,age)
        if self.model_index!=previous:self.best_distance=float(np.linalg.norm(goal-position))
        return action
