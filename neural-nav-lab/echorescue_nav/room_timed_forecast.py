"""Finite-horizon timed control/backup certificates over measured geometry.
All setpoints are untrusted; no actor truth, goals or planner map enter this model.
"""
from dataclasses import dataclass
import numpy as np

@dataclass
class SequenceResult:
    minimum:np.ndarray
    normal_minimum:np.ndarray
    loss_minimum:np.ndarray
    terminal_clearance:np.ndarray
    terminal_speed:np.ndarray
    positions:np.ndarray
    velocities:np.ndarray

class TimedForecast:
    steps=18
    dt=.1
    def __init__(self,forecast):
        self.base=forecast;self.loss=forecast.after_detection_loss()
    def clearance(self,positions,future,loss=False):
        f=self.loss if loss else self.base;xyz=np.atleast_2d(positions)
        bound=f.motion_clearance(xyz,future)
        if f.point_tree is not None:bound=np.minimum(bound,f.point_tree.query(xyz-f.position)[0])
        return np.minimum(bound,np.minimum(xyz-[0.,0.,0.],[10.,10.,4.]-xyz).min(1))
    def advance(self,positions,velocities,commands):
        velocity=velocities+np.clip((commands*1.5-velocities)/.35,-self.base.acceleration,self.base.acceleration)*self.dt
        return positions+velocity*self.dt,velocity
    def evaluate(self,programs,velocity):
        controls=np.asarray(programs,float)
        if controls.ndim==2:controls=controls[None]
        if controls.shape[1:]!=(self.steps,3) or not np.isfinite(controls).all():raise ValueError('Expected finite N x 18 x 3 controls')
        count=len(controls);p=np.tile(self.base.position,(count,1));v=np.tile(velocity,(count,1));normal=np.full(count,np.inf);lost=normal.copy();positions=[];velocities=[]
        for step in range(self.steps):
            p,v=self.advance(p,v,controls[:,step]);future=(step+1)*self.dt
            normal=np.minimum(normal,self.clearance(p,future));lost=np.minimum(lost,self.clearance(p,future,True));positions.append(p.copy());velocities.append(v.copy())
        return SequenceResult(np.minimum(normal,lost),normal,lost,np.minimum(self.clearance(p,1.8),self.clearance(p,1.8,True)),np.linalg.norm(v,axis=1),np.stack(positions,axis=1),np.stack(velocities,axis=1))
    @staticmethod
    def valid(result,programs,cap=.5):
        controls=np.asarray(programs,float)
        if controls.ndim==2:controls=controls[None]
        return (result.minimum>=.65)&(result.terminal_clearance>=.65)&(result.terminal_speed<=.15)&np.all(np.linalg.norm(controls,axis=2)<=cap+1e-10,axis=1)&np.all(np.abs(controls[:,-6:])<=1e-10,axis=(1,2))

def primitives(cap=.5):
    vectors=[np.zeros(3)]
    for speed in [min(.12,cap),min(.25,cap),cap]:
        for elevation in [-np.pi/4,0.,np.pi/4]:
            for angle in np.arange(8)*np.pi/4:vectors.append(speed*np.array([np.cos(elevation)*np.cos(angle),np.cos(elevation)*np.sin(angle),np.sin(elevation)]))
        vectors.extend([np.array([0.,0.,speed]),np.array([0.,0.,-speed])])
    return np.array(vectors)
