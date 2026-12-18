"""V11 acoustic emergency sidestep, independent of PPO and evaluator truth."""
from types import SimpleNamespace
import numpy as np
from .outage_safety import RecoveryShield
from .dynamic_gap_tracking import GapAwareShield
from .robust_sensing import valid_frame
class BackupShield(RecoveryShield):
    def __init__(self,env):
        super().__init__(env);self.proxy=SimpleNamespace(frame=None,sensor_age=0.,estimated_pos=None,prediction_acceleration=getattr(env,'prediction_acceleration',3.));self.echo_shield=GapAwareShield(self.proxy);self.escape=None;self.backup_cycles=0;self.backup_mode='lidar'
    def filter(self,command,velocity,ranges=None,rays=None,age=0.):
        normal,intervened=super().filter(command,velocity,ranges,rays,age);e=self.env;f=getattr(e,'echo_frame',None);ea=getattr(e,'echo_age',np.inf)
        self.backup_mode='lidar'
        if e.sensor_age<=.35:
            self.escape=None;return normal,intervened
        self.backup_mode='hold'
        if not valid_frame(f) or not np.isfinite(ea) or not 0<=ea<=.2:return normal,True
        # No route progress under blind LiDAR. Move only in response to a nearby
        # measured horizontal echo, never toward a simulator actor or goal.
        valid=(np.abs(f.rays[:,2])<.2)&(f.ranges>.05)&(f.ranges<2.8)
        desired=np.zeros(3)
        if valid.any():
            i=np.flatnonzero(valid)[np.argmin(f.ranges[valid])];toward=f.rays[i].copy();toward[2]=0;toward/=max(np.linalg.norm(toward),1e-9)
            if self.escape is None:
                lateral=np.array([-toward[1],toward[0],0.]);dots=f.rays@lateral
                # Select the more open lateral half-plane from this acoustic scan.
                plus=np.min(f.ranges[dots>.65],initial=6);minus=np.min(f.ranges[dots<-.65],initial=6)
                self.escape=lateral*(1 if plus>=minus else -1)
            lateral=np.array([-toward[1],toward[0],0.])
            if np.dot(lateral,self.escape)<0:lateral=-lateral
            desired=.15*lateral-.35*toward
            desired*=.4/max(.4,np.linalg.norm(desired))
        self.proxy.frame=f;self.proxy.sensor_age=ea;self.proxy.estimated_pos=e.estimated_pos
        # Sparse cone centres are not dense LiDAR tracks. Do not infer rigid
        # actor boxes from them: directly score measured returns with an angular
        # uncertainty margin, retaining the selected lateral escape direction.
        hit=(f.ranges>.05)&(f.ranges<5.95)
        points=f.position+f.rays[hit]*f.ranges[hit,None]-e.estimated_pos
        candidates=np.array([desired,-desired,np.zeros(3)])
        p=np.zeros((3,3));v=np.tile(np.asarray(velocity),(3,1));minimum=np.full(3,np.inf)
        for _ in range(10):
            v+=np.clip((candidates*1.5-v)/.35,-getattr(e,'prediction_acceleration',3.),getattr(e,'prediction_acceleration',3.))*.1;p+=v*.1
            if len(points):minimum=np.minimum(minimum,(np.linalg.norm(p[:,None,:]-points[None,:,:],axis=2)-np.minimum(.35,.12*f.ranges[hit])[None,:]).min(1))
            xyz=p+e.estimated_pos;minimum=np.minimum(minimum,np.minimum(xyz-[.3,.3,.3],[9.7,9.7,3.7]-xyz).min(1))
        if minimum[0]>=.65:index=0
        else:
            feasible=minimum>=.65
            index=int(np.argmax(np.where(feasible,[2.,1.,0.],-np.inf))) if feasible.any() else int(np.argmax(minimum))
            if not feasible.any():self.unavoidable+=1
        safe=candidates[index];self.last_command=safe.copy();self.backup_cycles+=1;self.backup_mode='acoustic';return safe,True
