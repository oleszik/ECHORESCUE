"""Matched range noise / dropout on actual Gazebo scans (no analytic fallback)."""
import numpy as np
from .physical_search import PhysicalPredictiveEnv

class NoisyPhysicalEnv(PhysicalPredictiveEnv):
    def reset(self,*,seed=None,options=None):
        self.noise_rng=np.random.default_rng(seed)
        return super().reset(seed=seed,options=options)
    def _observation(self):
        obs=super()._observation()
        self.dense_ranges=np.clip(self.dense_ranges+self.noise_rng.normal(0,.025,len(self.dense_ranges)),0,10)
        self.dense_ranges[self.noise_rng.random(len(self.dense_ranges))<.04]=10
        # The PPO sparse LiDAR input is corrupted too, independently sampled.
        self.lidar=np.clip(self.lidar+self.noise_rng.normal(0,.025,len(self.lidar)),0,10)
        self.lidar[self.noise_rng.random(len(self.lidar))<.04]=10
        obs[9:57]=self.lidar/10
        return obs
