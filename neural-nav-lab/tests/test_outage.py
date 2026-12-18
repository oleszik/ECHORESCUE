import numpy as np
from echorescue_nav.robust_sensing import SensorPipeline,ScanFrame
from echorescue_nav.outage_safety import OutagePipeline,FreshnessGate,RecoveryShield
from echorescue_nav.geometry import directions

def frame(t):return ScanFrame(t,np.array([5.,5.,2.]),directions(),np.ones(48)*5,np.zeros(3))
def test_transport_drop_holds_measured_frame_without_retiming():
    base=SensorPipeline(1,0);p=OutagePipeline(base,[[1.,3.]])
    first=p.scan(.9,np.zeros(3),directions(),np.ones(48)*4,np.eye(3),np.zeros(3));old=first.ranges.copy()
    for t in [1.,1.5,2.9]:
        p.estimate(np.array([t,0,0]),t);held=p.scan(t,np.ones(3),directions(),np.ones(48)*.2,np.eye(3),np.zeros(3));assert held is first and held.stamp==.9 and np.array_equal(held.ranges,old)
    assert p.dropped==3 and p.last_pose[0]>2
    assert p.scan(3.1,np.zeros(3),directions(),np.ones(48)*4,np.eye(3),np.zeros(3)).stamp==3.1

def test_recovery_needs_distinct_fresh_scans_then_bounded_ramp():
    g=FreshnessGate();assert g.update(frame(0),2.)[0]==0 and g.mode=='stale'
    assert g.update(frame(2.),0.)[0]==0
    for _ in range(5):assert g.update(frame(2.),.1)[0]==0
    assert g.update(frame(2.1),0.)[0]==0
    assert np.isclose(g.update(frame(2.2),0.)[0],.15) and g.releases==1
    assert .15<g.update(frame(2.7),0.)[0]<.5
    assert g.update(frame(3.3),0.)[0]==.5

def test_independent_shield_rejects_full_policy_command_when_stale():
    from types import SimpleNamespace
    e=SimpleNamespace(frame=frame(0),sensor_age=2.,estimated_pos=np.array([5.,5.,2.]),prediction_acceleration=3.)
    s=RecoveryShield(e);command,_=s.filter(np.ones(3),np.zeros(3));assert not command.any()
    for t in [2.,2.1]:
        e.frame=frame(t);e.sensor_age=0.;command,_=s.filter(np.ones(3),np.zeros(3));assert not command.any()
    e.frame=frame(2.2);command,_=s.filter(np.ones(3),np.zeros(3));assert np.linalg.norm(command)<=.150001

def test_hidden_turns_are_seeded_bounded_and_not_shared_fixed_motion():
    from echorescue_nav.outage_scenes import make_scene,actor_from_dict
    a=make_scene('hidden_turn_outage',13);b=make_scene('hidden_turn_outage',14);m=a.movers[0];clone=actor_from_dict(m.serial())
    assert a.hidden_turn_time!=b.hidden_turn_time
    for t in np.arange(0,120,.21):assert np.allclose(m.position(t),clone.position(t)) and np.linalg.norm(m.velocity(t))<=.551
    assert a.outages[0][0]<a.hidden_turn_time<a.outages[0][1]

def test_outage_does_not_pause_physics_or_actor_motion():
    from echorescue_nav.outage_env import OutageEnv
    e=OutageEnv('hidden_turn_outage');e.reset(seed=13);initial=e.scene.movers[0].position(0).copy();stale=0
    for _ in range(75):
        age=e.sensor_age;e.step(np.clip((e.goal-e.estimated_pos)/3,-1,1))
        if age>.35:stale+=1;assert not e.shield.last_command.any()
    assert e.steps==75 and stale>=20 and e.pipeline.dropped>=20
    assert np.linalg.norm(e.scene.movers[0].position(7.5)-initial)>.3

def test_outage_curriculum_has_three_progressive_families():
    from echorescue_nav.outage_env import OutageEnv
    from echorescue_nav.outage_scenes import FAMILIES
    e=OutageEnv('auto',planned=True)
    for tick,f in zip([0,1024,2048],FAMILIES):
        e.training_steps=tick;o,_=e.reset(seed=5);assert e.family==f and o.shape==(129,)
