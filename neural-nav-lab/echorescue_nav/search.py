"""Versioned sensor-only predictive shield experiments; leaves pilot unchanged."""
import numpy as np
from .env import NavigationEnv
from .geometry import directions, raycast


class PredictiveShield:
    def __init__(self, env, clearance=.40):
        self.env, self.clearance = env, clearance

    def filter(self, command, velocity, ranges, rays, age=0.):
        command=np.asarray(command,dtype=float)
        velocity=np.asarray(velocity,dtype=float)
        if (not np.all(np.isfinite(command)) or not np.all(np.isfinite(velocity)) or not np.isfinite(age) or age<0 or age>.25
                or not np.all(np.isfinite(self.env.dense_ranges))):
            return np.zeros(3),True
        command=np.clip(command,-1,1)
        points=self.env.dense_rays*self.env.dense_ranges[:,None]+getattr(self.env,"sensor_offset",0)
        points=points[self.env.dense_ranges<9.95]
        if not len(points):return command,False
        def clearance(commands):
            p=np.zeros((len(commands),3));v=np.tile(velocity,(len(commands),1))
            minimum=np.full(len(commands),np.inf)
            for _ in range(7):
                v+=np.clip((commands*1.5-v)/.35,-getattr(self.env,"prediction_acceleration",3.),getattr(self.env,"prediction_acceleration",3.))*.1
                p+=v*.1
                distance=np.linalg.norm(p[:,None,:]-points[None,:,:],axis=2).min(axis=1)
                minimum=np.minimum(minimum,distance)
            return minimum
        if clearance(command[None])[0]>=self.clearance:return command,False
        norm=np.linalg.norm(command)
        candidates=[np.zeros(3),np.clip(-np.asarray(velocity)/1.5,-1,1)]
        for scale in (1.,.5):
            for angle in (0,.52,-.52,1.05,-1.05,1.57,-1.57,2.1,-2.1,3.14):
                c,s=np.cos(angle),np.sin(angle)
                rot=np.array([c*command[0]-s*command[1],s*command[0]+c*command[1],command[2]])
                candidates.append(rot*scale)
                if scale==1:
                    for z in (-.6,.6):candidates.append(np.clip(rot+[0,0,z],-1,1)*scale)
        candidates=np.asarray(candidates)
        minimum=clearance(candidates)
        valid=minimum>=self.clearance
        if not valid.any():
            return candidates[np.argmax(minimum)],True
        score=np.sum(candidates*command,axis=1)-.3*np.linalg.norm(candidates-command,axis=1)+.1*np.minimum(minimum,1)
        score[~valid]=-np.inf
        return candidates[np.argmax(score)],True


class DenseSafetyEnv(NavigationEnv):
    def __init__(self,*args,clearance=.40,**kwargs):
        super().__init__(*args,**kwargs)
        self.dense_rays=np.vstack((directions(32,7),[[0,0,1],[0,0,-1]]))
        self.shield=PredictiveShield(self,clearance)
    def reset(self, *, seed=None, options=None):
        self.dense_rng=np.random.default_rng(seed)
        return super().reset(seed=seed,options=options)
    def _observe(self):
        result=super()._observe()
        self.dense_ranges=np.clip(raycast(self.pos,self.dense_rays,self.boxes)+self.dense_rng.normal(0,.015,len(self.dense_rays)),0,10)
        self.dense_ranges[self.dense_rng.random(len(self.dense_rays))<.005*self.level]=10
        return result
