from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import *

def test_body_world_round_trip_for_random_headings():
    for yaw in np.linspace(-np.pi,np.pi,51):
        R=yaw_rotation(yaw);v=np.array([.3,-.6,.1]);assert np.allclose(R@(R.T@v),v)

def test_motion_compensation_and_timestamped_mapping():
    f=ScanFrame(1.,np.array([1.,1.,2.]),np.array([[1.,0,0]]),np.array([4.]),np.zeros(3))
    rays,ranges=compensated_cloud(f,np.array([2.,1.,2.]));assert np.allclose(ranges,[3.]);assert np.allclose(rays,[[1,0,0]])
    p=RegisteredPlanner();p.frame=f;p.update([8,8,2],[],[])
    assert p.occupied[tuple(p.cell([5,1,2]))]
    assert not p.occupied[tuple(p.cell([9,8,2]))]
    p.update([8,8,2],[],[]);assert p.map_updates==1

def test_delay_is_monotonic_and_drift_is_bounded():
    p=SensorPipeline(12,3);last=-1
    for i in range(300):
        t=i*.1;pos=np.array([i*.01,1.,2.]);estimate=p.estimate(pos,t)
        f=p.scan(t,estimate,np.eye(3),np.ones(3),np.eye(3),np.zeros(3))
        assert f.stamp>=last and -1e-9<=t-f.stamp<=.200001
        assert np.max(np.abs(estimate-pos))<=.090001
        last=f.stamp

def test_stale_and_invalid_localization_stop_independently():
    frame=ScanFrame(0.,np.zeros(3),np.tile([1,0,0],(10,1)),np.ones(10),np.zeros(3))
    env=SimpleNamespace(frame=frame,estimated_pos=np.zeros(3),sensor_age=.36)
    shield=RobustShield(env);command,blocked=shield.filter([1,0,0],np.zeros(3));assert blocked and not command.any()
    env.sensor_age=0.;env.estimated_pos[:]=np.nan
    assert not shield.filter([1,0,0],np.zeros(3))[0].any()
    agent=RobustAgent(None)
    assert not agent.act(np.zeros(129),np.zeros(3),np.ones(3),frame,.36).any()
    assert agent.planner.map_updates==0

def test_invalid_measurement_pose_and_rays_stop_even_with_finite_ranges():
    frame=ScanFrame(0.,np.zeros(3),np.tile([1.,0,0],(10,1)),np.ones(10),np.zeros(3))
    env=SimpleNamespace(frame=frame,estimated_pos=np.zeros(3),sensor_age=0.)
    shield=RobustShield(env)
    frame.rays[0,0]=np.nan
    assert not shield.filter([1,0,0],np.zeros(3))[0].any()
    assert not RobustAgent(None).act(np.zeros(129),np.zeros(3),np.ones(3),frame,0.).any()

def test_observer_delegates_measurement_frames_without_changing_actions(tmp_path):
    from echorescue_nav.robust_env import RobustEnv
    from echorescue_nav.robust_view import RobustFlightView
    class Model:
        def predict(self,obs,deterministic=True):return np.clip(obs[:3]*10-obs[3:6],-1,1),None
    a=RobustEnv();b=RobustEnv();oa,_=a.reset(seed=90);ob,_=b.reset(seed=90)
    aa=RobustAgent(Model());ab=RobustAgent(Model());view=RobustFlightView(ab,tmp_path/'view.json')
    for _ in range(20):
        ca=aa.act(oa,a.estimated_pos,a.goal,a.frame,a.sensor_age);cb=ab.act(ob,b.estimated_pos,b.goal,b.frame,b.sensor_age)
        assert np.array_equal(ca,cb);assert np.array_equal(aa.planner.occupied,ab.planner.occupied)
        view.publish(b,b.rotation,np.zeros(3),b.path,1,b.family)
        oa,*_=a.step(ca);ob,*_=b.step(cb)
    assert aa.planner.map_updates==ab.planner.map_updates>0

def test_changed_candidate_weights_cannot_resume_evaluation(tmp_path):
    import json,pytest
    from echorescue_nav.robust_artifacts import verify_candidate
    (tmp_path/'candidate.json').write_text(json.dumps(dict(model_sha256='0'*64,source_sha256={})))
    (tmp_path/'model.zip').write_bytes(b'changed')
    with pytest.raises(ValueError,match='checksum'):verify_candidate(tmp_path/'model.zip')
