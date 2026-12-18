"""Experimental deterministic progress-triggered recovery among trained PPO seeds.

Switching reads estimated goal progress and accepted sensor timestamps only.
Mapping and the independent safety controller retain all state during recovery.
"""
import hashlib
from pathlib import Path
import numpy as np
from stable_baselines3 import PPO
from .dynamic_gap_tracking import GapAwareAgent
from .robust_sensing import valid_frame,MAX_AGE

RECOVERY=(('recovery_seed0.zip','9ff454279fb1b67b85e0a9db7efa528322dc54a3cb6d4d4199cba6ecc74dc10f'),('recovery_seed1.zip','844dea0214c92f2c796483eb4e0a793bd4e94c27cde5cca1e89574a57828c65a'))
class RecoveryAgent(GapAwareAgent):
    def __init__(self,model):
        super().__init__(model);root=Path(__file__).resolve().parents[1]/'models/planner_ppo_v6_recovery'
        self.models=[model]
        for name,expected in RECOVERY:
            p=root/name
            if hashlib.sha256(p.read_bytes()).hexdigest()!=expected:raise ValueError('Recovery policy checksum mismatch: '+name)
            self.models.append(PPO.load(p,device='cpu'))
        self.model_index=0;self.policy_switches=0;self.best_distance=np.inf;self.progress_stamp=None;self.visited_cells=set()
    def act(self,obs,position,goal,frame,age):
        if valid_frame(frame) and np.isfinite(age) and 0<=age<=MAX_AGE and np.all(np.isfinite(position)) and np.all(np.isfinite(goal)):
            now=frame.stamp+age;distance=float(np.linalg.norm(goal-position))
            cell=tuple(np.floor(np.asarray(position[:2])/1.).astype(int))
            if cell not in self.visited_cells:
                self.visited_cells.add(cell);self.progress_stamp=now
            if self.progress_stamp is None or distance<self.best_distance-.3:
                self.best_distance=distance;self.progress_stamp=now
            elif now-self.progress_stamp>=20.:
                self.model_index=(self.model_index+1)%len(self.models);self.model=self.models[self.model_index]
                self.progress_stamp=now;self.best_distance=distance;self.policy_switches+=1
        return super().act(obs,position,goal,frame,age)
