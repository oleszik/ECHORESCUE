"""Independent analytic acoustic cone first returns; never consumes LiDAR."""
import numpy as np
from .geometry import directions,raycast
from .robust_sensing import ScanFrame
class EchoSensor:
    def __init__(self,seed):
        self.rng=np.random.default_rng(seed+71031);self.rays=directions(8,3)
        spread=self.rays[:,None,:]+np.random.default_rng(451).normal(0,.12,(24,5,3));self.cones=spread/np.linalg.norm(spread,axis=2,keepdims=True);self.frame=None;self.tof=None;self.amplitude=None
    def measure(self,stamp,true_position,estimated_position,rotation,boxes):
        if self.frame is not None and stamp<=self.frame.stamp+1e-6:return self.frame
        true=raycast(true_position,self.cones.reshape(-1,3)@rotation.T,boxes,6.).reshape(24,5).min(1)
        echo=np.clip(true+self.rng.normal(0,.04,24),0,6);tof=np.round(2*echo/343/.00005)*.00005;echo=tof*343/2
        amplitude=.7*np.exp(-.08*echo)/(1+echo**2);drop=(self.rng.random(24)<.04)|(true>=6);amplitude[drop]=0
        # Explicit no-return mask: the safety cloud must not treat range limits as hits.
        echo[drop]=10.;self.tof=tof;self.amplitude=amplitude
        self.frame=ScanFrame(float(stamp),np.array(estimated_position).copy(),self.rays@rotation.T,echo,np.zeros(3));return self.frame
