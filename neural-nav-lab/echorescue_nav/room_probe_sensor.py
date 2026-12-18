"""Isolated CPU sensor extension. Baseline rays, noise and delay are preserved.

Attention accepts only measured risk centres; scene/actor geometry is confined
 to the existing environment's ray-cast sensor. No uncertainty is retired here.
"""
from types import MethodType
from collections import OrderedDict
import hashlib,json
from time import perf_counter
import numpy as np
from .geometry import directions
from .robust_sensing import SensorPipeline,ScanFrame

BASE_RAYS=np.vstack((directions(128,13),[[0.,0.,1.],[0.,0.,-1.]]));BASE_RAYS.flags.writeable=False


class ProbeAttention:
    def __init__(self):self.target=None;self.source_stamp=None;self.phase=0;self.last_stamp=None;self.last_choice={}
    def choose(self,stamp,position,rotation,hypotheses,age):
        if self.last_stamp is not None and stamp<=self.last_stamp:return np.empty((0,3)),dict(reason='already_sampled')
        self.last_stamp=float(stamp)
        if not np.isfinite(age) or age>.35:
            self.target=None;return np.empty((0,3)),dict(reason='stale_measured_input')
        if self.target is None or stamp-self.source_stamp>.6+1e-8:
            candidates=[q for q in hypotheses if getattr(q,'uncertain',True) and 0<=stamp-float(q.stamp)<=.6+1e-8 and np.asarray(q.centre).shape==(3,) and np.isfinite(q.centre).all()]
            if not candidates:self.target=None;return np.empty((0,3)),dict(reason='no_recent_uncertain_risk')
            q=min(candidates,key=lambda x:float(np.linalg.norm(np.asarray(x.centre)-position)))
            self.target=np.array(q.centre,float,copy=True);self.source_stamp=float(q.stamp);self.phase=0
        delta=(self.target-np.asarray(position))@np.asarray(rotation)
        if not np.isfinite(delta).all() or np.linalg.norm(delta)<.1:return np.empty((0,3)),dict(reason='invalid_measured_direction')
        azstep=2*np.pi/128;elstep=np.pi/18
        az=round(np.arctan2(delta[1],delta[0])/azstep)*azstep
        el=round(np.arctan2(delta[2],np.linalg.norm(delta[:2]))/elstep)*elstep
        phase=[.25,.5,.75][self.phase%3];self.phase+=1
        azimuth,elevation=np.meshgrid(az+(np.arange(-2,3)+phase)*azstep,np.clip(el+np.arange(-1,2)*elstep,-np.pi/2+.01,np.pi/2-.01))
        rays=np.column_stack((np.cos(elevation.ravel())*np.cos(azimuth.ravel()),np.cos(elevation.ravel())*np.sin(azimuth.ravel()),np.sin(elevation.ravel())))
        choice=dict(reason='measured_uncertain_risk',target=self.target.tolist(),source_stamp=self.source_stamp,phase=phase,probe_count=len(rays))
        self.last_choice=choice;return rays,choice


class ProbePipeline(SensorPipeline):
    def __init__(self,seed=0,stage=3):super().__init__(seed,stage);self._init_auxiliary()
    def _init_auxiliary(self):
        raw=json.dumps(self.rng.bit_generator.state,sort_keys=True).encode();seed=int.from_bytes(hashlib.sha256(raw+b'probe-noise-v1').digest()[:8],'little')
        self.probe_rng=np.random.default_rng(seed);self.fused_history=OrderedDict((f.stamp,ScanFrame(f.stamp,f.position.copy(),f.rays.copy(),f.ranges.copy(),f.offset.copy())) for f in self.history)
    @classmethod
    def wrap(cls,original):
        if isinstance(original,cls):return original
        if type(original) is not SensorPipeline:raise TypeError('CPU SensorPipeline required')
        result=cls.__new__(cls);result.__dict__.update(original.__dict__);result._init_auxiliary();return result
    def scan(self,stamp,measured_position,rays,ranges,rotation,offset):
        if len(rays)<len(BASE_RAYS) or len(ranges)!=len(rays):raise ValueError('Full baseline prefix required')
        fresh=self.last_scan is None or stamp>self.last_scan+1e-6
        baseline=super().scan(stamp,measured_position,np.asarray(rays)[:len(BASE_RAYS)],np.asarray(ranges)[:len(BASE_RAYS)],rotation,offset)
        if fresh:
            extra=np.asarray(ranges)[len(BASE_RAYS):].copy()
            if len(extra):
                extra=np.clip(extra+self.probe_rng.normal(0,.025,len(extra)),0,10);extra[self.probe_rng.random(len(extra))<.04]=10
            source=self.history[-1]
            frame=ScanFrame(source.stamp,source.position.copy(),np.vstack((source.rays,np.asarray(rays)[len(BASE_RAYS):]@rotation.T)),np.r_[source.ranges,extra],source.offset.copy())
            self.fused_history[float(stamp)]=frame
            while len(self.fused_history)>12:self.fused_history.popitem(last=False)
        return self.fused_history[baseline.stamp]


def install(env):
    """Wrap only the CPU observation method; plant, shield and resets are retained."""
    if getattr(env,'probe_installed',False):raise ValueError('Probe sensor already installed')
    original_observe=env._observe;original_reset=env.reset
    env.probe_installed=True;env.probe_attention=ProbeAttention();env.probe_acquisitions=[];env.probe_observe_seconds=[];env._probe_resetting=False;env._probe_seen_pipeline=None
    def reset(self,*args,**kwargs):
        self.probe_attention=ProbeAttention();self.probe_acquisitions=[];self.probe_observe_seconds=[];self._probe_resetting=True
        try:return original_reset(*args,**kwargs)
        finally:self._probe_resetting=False
    def observe(self):
        start=perf_counter();choice=None
        if getattr(self,'ready',False) and hasattr(self,'pipeline'):
            if not isinstance(self.pipeline,ProbePipeline):self.pipeline=ProbePipeline.wrap(self.pipeline);self.probe_attention=ProbeAttention()
            stamp=self.steps*self.dt
            if self.pipeline.last_scan is None or stamp>self.pipeline.last_scan+1e-6:
                self.body_rays=BASE_RAYS.copy();extras=np.empty((0,3));choice=dict(reason='reset_baseline_only')
                if not self._probe_resetting:
                    shield=getattr(self,'shield',None);forecast=getattr(shield,'forecast',None)
                    risks=[] if forecast is None else list(forecast.tracks)
                    extras,choice=self.probe_attention.choose(stamp,self.estimated_pos,self.rotation,risks,(np.inf if getattr(self,'frame',None) is None else max(0.,stamp-self.frame.stamp)))
                self.body_rays=np.vstack((BASE_RAYS,extras));choice=dict(stamp=float(stamp),**choice)
        answer=original_observe()
        elapsed=perf_counter()-start
        if choice is not None:
            choice.update(ray_count=len(self.body_rays),baseline_ray_count=len(BASE_RAYS),observe_seconds=elapsed);self.probe_acquisitions.append(choice)
        self.probe_observe_seconds.append(elapsed)
        return answer
    env.reset=MethodType(reset,env);env._observe=MethodType(observe,env)
    return env


def make_env():
    from .room_uncertain_world import make_env as original
    return install(original())
