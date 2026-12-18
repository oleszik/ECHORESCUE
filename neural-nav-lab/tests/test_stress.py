import numpy as np
from echorescue_nav.stress_scenes import FAMILIES,ScheduledMover,make_scene,actor_from_dict,visibility_fraction
from echorescue_nav.dynamic_scenes import moving_collision

def test_stress_routes_have_real_nominal_conflicts_and_initial_occlusion():
    for family in FAMILIES:
        for seed in range(20):
            s=make_scene(family,seed);duration=np.linalg.norm(s.goal-s.start)/.75
            assert any(moving_collision(s.start+(s.goal-s.start)*t/duration,s.start+(s.goal-s.start)*min(t+.1,duration)/duration,s.movers,t,t+.1) for t in np.arange(0,duration,.1))
            visibility=visibility_fraction(s.start,s.movers[0].box(0),s.boxes)
            assert visibility<.25 if family.startswith('occluded') else visibility>.95

def test_scheduled_actor_is_continuous_bounded_and_really_pauses_then_restarts():
    m=make_scene('stop_start',42).movers[0];assert isinstance(m,ScheduledMover)
    speeds=[np.linalg.norm(m.velocity(t)) for t in np.arange(0,120,.05)]
    assert max(speeds)<=.551
    for t in m.times[1:-1]:assert np.linalg.norm(m.position(t-1e-5)-m.position(t+1e-5))<1e-4
    a,b=m.dwells[0];assert np.allclose(m.position(a),m.position(b)) and not m.velocity((a+b)/2).any()
    assert np.linalg.norm(m.velocity(b+2))>.15
    restored=actor_from_dict(m.serial());assert np.allclose(restored.position(19.2),m.position(19.2))

def test_stress_resets_and_curriculum_retain_observation_contract():
    from echorescue_nav.stress_env import StressEnv
    e=StressEnv('auto',planned=True)
    for ticks,expected in [(0,FAMILIES[0]),(2048,FAMILIES[1]),(4096,FAMILIES[2])]:
        e.training_steps=ticks;o,i=e.reset(seed=19);assert e.family==expected and o.shape==(129,) and np.isfinite(o).all()
        o,r,t,tr,i=e.step(np.zeros(3));assert np.isfinite(r) and np.isfinite(o).all()

def test_occlusion_metrics_never_change_policy_inputs_or_actions():
    from echorescue_nav.stress_env import StressEnv
    from echorescue_nav.dynamic_measured import MeasuredAgent
    class Model:
        def predict(self,o,deterministic=True):return np.clip(o[:3]*10,-1,1),None
    a=StressEnv('occluded_stop_start');b=StressEnv('occluded_stop_start');oa,_=a.reset(seed=45);ob,_=b.reset(seed=45);aa=MeasuredAgent(Model());ab=MeasuredAgent(Model())
    for _ in range(15):
        b.audit.maximum_visibility=99.;b.audit.hidden_steps=999
        ca=aa.act(oa,a.estimated_pos,a.goal,a.frame,a.sensor_age);cb=ab.act(ob,b.estimated_pos,b.goal,b.frame,b.sensor_age)
        assert np.array_equal(ca,cb)
        oa,*_=a.step(ca);ob,*_=b.step(cb);assert np.array_equal(a.pos,b.pos) and np.array_equal(oa,ob)
