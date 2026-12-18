"""Interleaved dense attention from measured risks; no risk retirement here."""
from types import MethodType
import numpy as np
from .room_probe_sensor import make_env as original_env,ProbePipeline
from .room_responsive_probe_sensor import ResponsiveAttention

class DenseAttention(ResponsiveAttention):
    def choose(self,stamp,position,rotation,hypotheses,age):
        rays,choice=super().choose(stamp,position,rotation,hypotheses,age)
        if not len(rays):return rays,choice
        delta=(np.asarray(choice['target'])-np.asarray(position))@np.asarray(rotation)
        az=np.arctan2(delta[1],delta[0]);el=np.arctan2(delta[2],np.linalg.norm(delta[:2]))
        phase=choice['phase']-.5
        # Same measured source retained across three phase offsets. No hidden
        # scene information, actor identity or newer delayed frame is used.
        azstep=2*np.pi/128;elstep=np.pi/18
        aa,ee=np.meshgrid(az+(np.arange(-6,7)+phase)*azstep/3,
                         np.clip(el+(np.arange(-4,5)+phase)*elstep/2,-np.pi/2+.01,np.pi/2-.01))
        rays=np.column_stack((np.cos(ee.ravel())*np.cos(aa.ravel()),np.cos(ee.ravel())*np.sin(aa.ravel()),np.sin(ee.ravel())))
        choice=dict(choice,probe_count=len(rays),sampling='13x9 three-phase measured-centre angular scan')
        self.last_choice=choice
        return rays,choice


def make_env():
    env=original_env();original_observe=env._observe
    def observe(self):
        if getattr(self,'ready',False) and hasattr(self,'pipeline') and not isinstance(self.pipeline,ProbePipeline):
            self.pipeline=ProbePipeline.wrap(self.pipeline);self.probe_attention=DenseAttention()
        elif not isinstance(self.probe_attention,DenseAttention):self.probe_attention=DenseAttention()
        return original_observe()
    env._observe=MethodType(observe,env);return env
