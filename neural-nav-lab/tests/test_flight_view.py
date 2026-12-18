from types import SimpleNamespace
import numpy as np
from echorescue_nav.flight_view import FlightView
from echorescue_nav.mapping import PlannedAgent
from echorescue_nav.detour_scenes import DetourEnv
from echorescue_nav.planned_model import load_planned


def test_observer_does_not_change_controller_actions_or_sensor_map(tmp_path):
    model,_=load_planned()
    a,b=DetourEnv('u_trap'),DetourEnv('u_trap')
    oa,_=a.reset(seed=42);ob,_=b.reset(seed=42)
    plain,observed=PlannedAgent(model),PlannedAgent(model)
    view=FlightView(observed,tmp_path/'view.json')
    for _ in range(30):
        aa=plain.act(oa,a.pos,a.goal,a.dense_rays,a.dense_ranges)
        ab=observed.act(ob,b.pos,b.goal,b.dense_rays,b.dense_ranges)
        np.testing.assert_array_equal(aa,ab)
        snapshot=view.publish(b,np.eye(3),np.zeros(3),b.path,1,'u_trap')
        assert snapshot['waypoint'] is not None
        np.testing.assert_array_equal(plain.planner.occupied,observed.planner.occupied)
        oa,*_=a.step(aa);ob,*_=b.step(ab)
        np.testing.assert_array_equal(oa,ob)


def test_native_sensor_points_use_measured_pose_transform(tmp_path):
    agent=PlannedAgent(None);view=FlightView(agent,tmp_path/'view.json')
    env=SimpleNamespace(pos=np.array([1.,2.,3.]),goal=np.array([8.,5.,2.]),dense_rays=np.array([[1.,0,0]]),dense_ranges=np.array([2.]),sensor_offset=np.array([0.,0.,.13]))
    rotation=np.array([[0.,-1.,0],[1.,0.,0],[0.,0.,1.]])
    snapshot=view.publish(env,rotation,rotation@env.sensor_offset,[env.pos],1,'test')
    np.testing.assert_allclose(snapshot['lidar_body'],[[2.,0, .13]])
    np.testing.assert_allclose(snapshot['lidar_world'],[[1.,4.,3.13]])
    view.restarting()
    import json
    cleared=json.loads((tmp_path/'view.json').read_text())
    assert cleared['phase']=='restarting' and cleared['route']==[] and cleared['lidar_world']==[]
