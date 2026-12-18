"""Diagnostic-only ownership of original measured patches; no world labels."""
import numpy as np
from .robust_sensing import valid_frame
from .room_launch_admission import pack
from .room_fast_navigation import FastPauseAgent

class OwnedObservations:
    def __init__(self):self.patches={}
    def observe(self,guard,frame):
        if not valid_frame(frame):return []
        hit=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)
        points=frame.position+frame.offset+frame.rays[hit]*frame.ranges[hit,None]
        points=points[(points[:,2]>.65)&(points[:,2]<3.35)]
        self.patches={k:p for k,p in self.patches.items() if frame.stamp-k[0]<=2.}
        records=[]
        for q in guard.provisional_hypotheses:
            states=[s for s in guard.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8]
            key=(float(q.stamp),tuple(float(v) for v in q.centre))
            if not q.retained and abs(q.stamp-frame.stamp)<=1e-8 and states:
                patch=points[np.all(np.abs(points-q.centre)<=states[0].half+.06,axis=1)]
                if key not in self.patches:self.patches[key]=patch.copy()
            patch=self.patches.get(key)
            records.append(dict(centre=q.centre.tolist(),stamp=float(q.stamp),retained=bool(q.retained),visible=bool(q.visible),
                                observed_span=float(q.observed_span),source='original_observation' if patch is not None else 'unavailable',
                                patch=[] if patch is None else patch.tolist(),moving_latch=bool(any(s.moving for s in states)),
                                histories=[[(float(t),p.tolist()) for t,p in s.history] for s in states]))
        if len(self.patches)>512:
            for k in sorted(self.patches,key=lambda k:k[0])[:-512]:del self.patches[k]
        return records

class CaptureAgent(FastPauseAgent):
    def __init__(self,*args,**kwargs):super().__init__(*args,**kwargs);self.capture_records=[];self.ownership=OwnedObservations()
    def act(self,obs,position,goal,frame,age):
        action=super().act(obs,position,goal,frame,age)
        if len(self.capture_records)<256:
            self.capture_records.append(dict(control_number=len(self.capture_records)+1,
                inputs=pack(frame,position,np.asarray(obs[3:6],float)*2,age,self.sensor_view.prediction_acceleration),
                hypotheses=self.ownership.observe(self.advisory,frame)))
        return action
