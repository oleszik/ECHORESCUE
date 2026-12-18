"""Native-Gazebo sensor adapter for the frozen predictive-shield candidate."""
import numpy as np
from .gazebo_env import GazeboNavigationEnv
from .search import PredictiveShield


class PhysicalPredictiveEnv(GazeboNavigationEnv):
    def __init__(self,world_metadata):
        super().__init__(world_metadata,sensors='lidar')
        self.shield=PredictiveShield(self,.60)
        self.prediction_acceleration=2.
        self.sensor_offset=np.array([0,0,.13])
    def _observation(self):
        result=super()._observation()
        with self.lock:
            scan=self.scan
            az=scan.angle_min+np.arange(scan.count)*scan.angle_step
            el=scan.vertical_angle_min+np.arange(scan.vertical_count)*scan.vertical_angle_step
            az,el=np.meshgrid(az,el)
            self.dense_rays=np.column_stack((np.cos(el.ravel())*np.cos(az.ravel()),np.cos(el.ravel())*np.sin(az.ravel()),np.sin(el.ravel())))
            self.dense_ranges=np.nan_to_num(np.array(scan.ranges),nan=0,posinf=10,neginf=0)
        return result

    def step(self,action):
        command=np.asarray(action)*.5
        delta=self.goal-self.pos
        if np.linalg.norm(delta)<1.:
            command=np.clip(.8*delta-.2*self.velocity,-.5,.5)
        return super().step(command)
