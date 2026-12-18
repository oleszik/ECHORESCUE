"""Preempt an orphaned probe ROI when another measured risk needs attention."""
from types import MethodType
import numpy as np
from .room_probe_sensor import make_env as original_env,ProbeAttention as OriginalAttention,ProbePipeline


class ResponsiveAttention(OriginalAttention):
    def choose(self,stamp,position,rotation,hypotheses,age):
        active=[q for q in hypotheses if getattr(q,'uncertain',True) and 0<=stamp-float(q.stamp)<=.6+1e-8 and np.asarray(q.centre).shape==(3,) and np.isfinite(q.centre).all()]
        previous=None
        if self.target is not None and active and all(np.linalg.norm(np.asarray(q.centre)-self.target)>.5 for q in active):
            previous=self.target.tolist();self.target=None
        rays,choice=super().choose(stamp,position,rotation,hypotheses,age)
        if previous is not None:choice=dict(choice,preempted_target=previous)
        return rays,choice


def make_env():
    env=original_env();original_observe=env._observe
    def observe(self):
        if getattr(self,'ready',False) and hasattr(self,'pipeline') and not isinstance(self.pipeline,ProbePipeline):
            self.pipeline=ProbePipeline.wrap(self.pipeline);self.probe_attention=ResponsiveAttention()
        elif not isinstance(self.probe_attention,ResponsiveAttention):self.probe_attention=ResponsiveAttention()
        return original_observe()
    env._observe=MethodType(observe,env);return env
