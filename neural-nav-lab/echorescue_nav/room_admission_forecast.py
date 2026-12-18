"""Batched implementation of the unchanged timed clearance model.
Common static/raw-return distances are queried once for both risk scenarios.
"""
import numpy as np
from .room_timed_forecast import TimedForecast,SequenceResult

class AdmissionForecast(TimedForecast):
    def bounds(self,positions,future):
        xyz=np.asarray(positions,float).reshape(-1,3)
        times=np.broadcast_to(future,np.asarray(positions).shape[:-1]).reshape(-1)
        f=self.base
        common=np.minimum(xyz,[10.,10.,4.]-xyz).min(1)
        if f.point_tree is not None:common=np.minimum(common,f.point_tree.query(xyz-f.position)[0])
        for stamp,tree,_ in f.hazard_trees:
            common=np.minimum(common,tree.query(xyz)[0]-f.unknown_speed*(f.now-stamp+times))
        results=[]
        for model in [self.base,self.loss]:
            bound=common.copy()
            for q in model.tracks:
                duration=model.now-q.stamp+times
                centre=q.centre[None,:2]+q.velocity[None,:2]*duration[:,None]
                uncertainty=(model.unknown_speed if q.uncertain else .12)*duration
                delta=np.abs(xyz[:,:2]-centre)-np.maximum(q.half[:2],[.3,.3])-uncertainty[:,None]
                signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)
                bound=np.minimum(bound,signed)
            results.append(bound.reshape(np.asarray(positions).shape[:-1]))
        return results
    def evaluate(self,programs,velocity):
        controls=np.asarray(programs,float)
        if controls.ndim==2:controls=controls[None]
        if controls.shape[1:]!=(18,3) or not np.isfinite(controls).all():raise ValueError('Expected finite N x 18 x 3 controls')
        p=np.tile(self.base.position,(len(controls),1));v=np.tile(velocity,(len(controls),1));positions=[];velocities=[]
        for step in range(18):
            p,v=self.advance(p,v,controls[:,step]);positions.append(p.copy());velocities.append(v.copy())
        positions=np.stack(positions,axis=1);velocities=np.stack(velocities,axis=1)
        normal,loss=self.bounds(positions,np.arange(1,19)[None,:]*.1)
        return SequenceResult(np.minimum(normal.min(1),loss.min(1)),normal.min(1),loss.min(1),np.minimum(normal[:,-1],loss[:,-1]),np.linalg.norm(v,axis=1),positions,velocities)
    def refuge_bounds(self,positions):
        # A finite additional reserve, not an invariant-safe-set claim.
        positions=np.atleast_2d(positions)
        points=np.repeat(positions[:,None,:],7,axis=1)
        a,b=self.bounds(points,np.arange(18,25)[None,:]*.1)
        return np.minimum(a.min(1),b.min(1))
    def extension_bounds(self,result):
        p=result.positions[:,-1].copy();v=result.velocities[:,-1].copy();points=[]
        for step in range(6):
            p,v=self.advance(p,v,np.zeros_like(v));points.append(p.copy())
        points=np.stack(points,axis=1)
        a,b=self.bounds(points,np.arange(19,25)[None,:]*.1)
        return np.minimum(a.min(1),b.min(1))
