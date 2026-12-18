"""Reproduce the measured-state best-effort ordering regression without physics."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.geometry import directions
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.return_safety import ReturnShield
from echorescue_nav.escape_safety import EscapeShield
from echorescue_nav.training import atomic_json
rows=[]
for cls in [ReturnShield,EscapeShield]:
    p=np.array([8.9,5.2,1.5]);rays=directions(16,3)
    f=ScanFrame(1.,p,rays,np.full(len(rays),10.),np.zeros(3))
    e=SimpleNamespace(frame=f,sensor_age=.2,estimated_pos=p,echo_frame=None,echo_age=np.inf)
    shield=cls(e);q=Track(np.array([8.49,5.,1.7]),np.array([.2,.5,1.]),np.array([.55,0.,0.]),1.,9)
    q.history=[(.4+i*.15,q.centre.copy()) for i in range(5)];shield.return_tracker.tracks=[q];shield.return_tracker.last_stamp=1.
    command,_=shield.filter(np.zeros(3),np.zeros(3));rows.append(dict(controller=cls.__name__,command=command.tolist(),best_effort=shield.return_best_effort,margin=shield.return_margin))
assert rows[0]['command'][0]<-.2 and rows[1]['command'][1]>.2 and rows[1]['command'][0]>=-1e-8
atomic_json('runs/escape_v13/signed-regression.json',dict(scope='Synthetic measured-track development regression; not a physical flight',passed=True,rows=rows));print(rows)
