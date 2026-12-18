import numpy as np
from echorescue_nav.continuous_scenes import FAMILIES,make_scene,VelocityActor,actor_from_dict
from echorescue_nav.dynamic_scenes import moving_collision

def test_continuous_routes_have_guaranteed_moving_conflicts():
    for f in FAMILIES:
        for seed in range(15):
            s=make_scene(f,seed);d=np.linalg.norm(s.goal-s.start)/.75
            assert any(moving_collision(s.start+(s.goal-s.start)*t/d,s.start+(s.goal-s.start)*min(t+.1,d)/d,s.movers,t,t+.1) for t in np.arange(0,d,.1))
            assert s.serial()['survey_hold_s']==0

def test_rapid_reversal_is_integrated_continuous_and_roundtrips():
    for f in ['abrupt_reversal','occluded_reversal']:
        m=make_scene(f,8).movers[0];assert isinstance(m,VelocityActor);clone=actor_from_dict(m.serial())
        for t in np.arange(0,120,.17):
            assert np.allclose(m.position(t),clone.position(t)) and np.linalg.norm(m.velocity(t))<=.551
            derivative=(m.position(t+1e-5)-m.position(t-1e-5))/2e-5 if t>0 else m.velocity(0)
            assert np.allclose(derivative,m.velocity(t),atol=1e-3)
        t=m.reversal_times[0];assert np.dot(m.velocity(t-.11),m.velocity(t+.11))<-.15

def test_no_programmed_hold_and_actions_control_immediate_flight():
    from echorescue_nav.continuous_env import ContinuousEnv
    a=ContinuousEnv();b=ContinuousEnv();a.reset(seed=13);b.reset(seed=13)
    assert np.array_equal(a.control_goal,a.goal) and len(a.body_rays)==834
    for _ in range(5):a.step(np.zeros(3));b.step(np.array([1.,0.,0.]))
    assert np.linalg.norm(a.pos-b.pos)>.02

def test_continuous_curriculum_preserves_policy_observation_contract():
    from echorescue_nav.continuous_env import ContinuousEnv
    e=ContinuousEnv('auto',planned=True)
    for ticks,f in zip([0,2048,4096],FAMILIES):
        e.training_steps=ticks;o,i=e.reset(seed=11);assert e.family==f and o.shape==(129,) and np.isfinite(o).all()
        assert np.array_equal(e.control_goal,e.goal)

def test_audit_changes_do_not_change_observations_or_control():
    from echorescue_nav.continuous_env import ContinuousEnv
    from echorescue_nav.dynamic_measured import MeasuredAgent
    class Model:
        def predict(self,o,deterministic=True):return np.clip(o[:3]*10,-1,1),None
    a=ContinuousEnv('occluded_reversal');b=ContinuousEnv('occluded_reversal');oa,_=a.reset(seed=15);ob,_=b.reset(seed=15);aa=MeasuredAgent(Model());ab=MeasuredAgent(Model())
    for _ in range(12):
        b.audit.base.hidden_steps=999;b.audit.reversals=999
        ca=aa.act(oa,a.estimated_pos,a.goal,a.frame,a.sensor_age);cb=ab.act(ob,b.estimated_pos,b.goal,b.frame,b.sensor_age)
        assert np.array_equal(ca,cb)
        oa,*_=a.step(ca);ob,*_=b.step(cb);assert np.array_equal(a.pos,b.pos) and np.array_equal(oa,ob)
