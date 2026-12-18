"""V10 freshness-only recovery; independent agent and safety gates."""
import numpy as np
from .robust_sensing import SensorPipeline,valid_frame,MAX_AGE
from .dynamic_gap_tracking import GapAwareShield
from .dynamic_measured import MeasuredAgent

class OutagePipeline:
    """Environment transport fault. The controller never reads this schedule."""
    def __init__(self,base,windows,epoch=0.):self.base=base;self.windows=windows;self.epoch=epoch;self.dropped=0
    def __getattr__(self,name):return getattr(self.base,name)
    def scan(self,stamp,*args):
        if any(a<=stamp-self.epoch<b for a,b in self.windows):
            self.dropped+=1
            if self.base.current is None:raise RuntimeError('Outage before initial measured scan')
            return self.base.current
        return self.base.scan(stamp,*args)

class FreshnessGate:
    def __init__(self):self.waiting=False;self.count=0;self.last_stamp=None;self.ramp_start=None;self.mode='normal';self.releases=0
    def update(self,frame,age):
        valid=valid_frame(frame) and np.isfinite(age) and 0<=age<=MAX_AGE
        entered=False
        if not valid:
            entered=not self.waiting;self.waiting=True;self.count=0;self.mode='stale';self.ramp_start=None
            if frame is not None:self.last_stamp=frame.stamp
            return 0.,entered
        now=frame.stamp+age
        if self.waiting:
            if self.last_stamp is None or frame.stamp>self.last_stamp+1e-6:self.count+=1;self.last_stamp=frame.stamp
            if self.count<3:self.mode='reacquire';return 0.,False
            self.waiting=False;self.ramp_start=now;self.releases+=1
        if self.ramp_start is not None and now-self.ramp_start<1.:
            self.mode='ramp';return .15+.35*max(0,now-self.ramp_start),False
        self.mode='normal';return .5,False

class RecoveryShield(GapAwareShield):
    def __init__(self,env):super().__init__(env);self.gate=FreshnessGate();self.reacquire_holds=0
    def filter(self,command,velocity,ranges=None,rays=None,age=0.):
        cap,entered=self.gate.update(self.env.frame,self.env.sensor_age)
        if entered:self.tracker.tracks=[]
        if cap==0:
            if self.gate.mode=='reacquire':self.tracker.update(self.env.frame);self.reacquire_holds+=1
            self.brakes+=1;self.last_command=np.zeros(3);return self.last_command.copy(),True
        safe,intervened=super().filter(command,velocity,ranges,rays,age);norm=np.linalg.norm(safe)
        if norm>cap:safe=safe*(cap/norm);intervened=True
        self.last_command=safe.copy();return safe,intervened

class RecoveryAgent(MeasuredAgent):
    def __init__(self,model):super().__init__(model);self.gate=FreshnessGate()
    def act(self,obs,position,goal,frame,age):
        cap,entered=self.gate.update(frame,age)
        if entered:self.planner.tracker.tracks=[]
        if cap==0:return np.zeros(3)
        action=super().act(obs,position,goal,frame,age);norm=np.linalg.norm(action)
        return action*min(1.,2*cap/max(norm,1e-9))
