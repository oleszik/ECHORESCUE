from types import SimpleNamespace
import numpy as np
from echorescue_nav.escape_safety import EscapeShield
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.geometry import directions

def test_signed_overlap_does_not_choose_a_path_through_approaching_actor():
    p=np.array([8.9,5.2,1.5]);rays=directions(16,3);frame=ScanFrame(1.,p,rays,np.full(len(rays),10.),np.zeros(3));e=SimpleNamespace(frame=frame,sensor_age=.2,estimated_pos=p,echo_frame=None,echo_age=np.inf)
    s=EscapeShield(e);q=Track(np.array([8.49,5.,1.7]),np.array([.2,.5,1.]),np.array([.55,0.,0.]),1.,9);q.history=[(.4+i*.15,q.centre.copy()) for i in range(5)];s.return_tracker.tracks=[q];s.return_tracker.last_stamp=1.
    cmd,_=s.filter(np.zeros(3),np.zeros(3));assert s.return_best_effort==1
    assert cmd[0]>=-1e-8 and cmd[1]>.2

def test_signed_guard_still_stops_on_invalid_pose():
    p=np.array([np.nan,5.,2.]);rays=directions(16,3);f=ScanFrame(1.,np.array([5.,5.,2.]),rays,np.full(len(rays),10.),np.zeros(3));e=SimpleNamespace(frame=f,sensor_age=.1,estimated_pos=p)
    cmd,_=EscapeShield(e).filter(np.ones(3),np.zeros(3));assert np.array_equal(cmd,np.zeros(3))

def test_rejected_or_incomplete_experiment_cannot_load_runtime(monkeypatch,tmp_path):
    import json,pytest
    from echorescue_nav import escape_model
    monkeypatch.chdir(tmp_path);monkeypatch.setattr(escape_model,'verify_frozen',lambda:{})
    monkeypatch.setattr(escape_model.PPO,'load',lambda *a,**k:pytest.fail('Unqualified weights must not load'))
    with pytest.raises(ValueError,match='not completed'):escape_model.load_escape()
    p=tmp_path/'experiments/escape_v13/verdict.json';p.parent.mkdir(parents=True);p.write_text(json.dumps(dict(status='rejected_escape_gate',gates=dict(v13=False))))
    with pytest.raises(ValueError,match='failed'):escape_model.load_escape()
