from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_probe_sensor import BASE_RAYS,ProbePipeline,ProbeAttention
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation


def test_baseline_noise_delay_and_pose_are_bitwise_preserved_with_variable_probes():
    baseline=SensorPipeline(51001,3);candidate=ProbePipeline(51001,3);attention=ProbeAttention();rotation=yaw_rotation(.3)
    for i in range(30):
        stamp=i*.1;p=np.array([4.,5.,2.]);bpos=baseline.estimate(p,stamp);cpos=candidate.estimate(p,stamp)
        np.testing.assert_array_equal(bpos,cpos)
        risk=SimpleNamespace(centre=np.array([7.,5.,2.]),stamp=stamp,uncertain=True)
        extra,_=attention.choose(stamp,cpos,rotation,[risk] if i%7 else [],0.)
        rays=np.vstack((BASE_RAYS,extra));ranges=np.linspace(1.,8.,len(BASE_RAYS));full=np.r_[ranges,np.full(len(extra),3.)]
        b=baseline.scan(stamp,bpos,BASE_RAYS,ranges,rotation,np.zeros(3));c=candidate.scan(stamp,cpos,rays,full,rotation,np.zeros(3))
        assert b.stamp==c.stamp
        np.testing.assert_array_equal(b.rays,c.rays[:len(BASE_RAYS)]);np.testing.assert_array_equal(b.ranges,c.ranges[:len(BASE_RAYS)])
        np.testing.assert_array_equal(b.position,c.position)
        assert candidate.rng.bit_generator.state==baseline.rng.bit_generator.state
        before=c.ranges.copy();again=candidate.scan(stamp,cpos,rays,full,rotation,np.zeros(3));np.testing.assert_array_equal(before,again.ranges)


def test_attention_uses_measured_centre_and_holds_its_owned_source():
    a=ProbeAttention();q=SimpleNamespace(centre=np.array([7.,5.,2.]),stamp=0.,uncertain=True)
    rays,record=a.choose(.1,np.array([4.,5.,2.]),np.eye(3),[q],0.)
    assert len(rays)==15 and record['phase']==.25
    np.testing.assert_allclose(np.linalg.norm(rays,axis=1),1.)
    q.centre[:]=100.
    _,next_record=a.choose(.2,np.array([4.,5.,2.]),np.eye(3),[],0.)
    assert next_record['target']==[7.,5.,2.] and next_record['phase']==.5


def test_attention_rejects_stale_input_and_has_no_oracle_fallback():
    a=ProbeAttention();assert not len(a.choose(.1,np.zeros(3),np.eye(3),[],0.)[0])
    q=SimpleNamespace(centre=np.array([1.,0.,0.]),stamp=.1,uncertain=True)
    assert not len(a.choose(.2,np.zeros(3),np.eye(3),[q],.36)[0])


def test_wrapping_existing_pipeline_does_not_consume_baseline_randomness():
    b=SensorPipeline(52,3);state=b.rng.bit_generator.state
    c=ProbePipeline.wrap(b)
    assert c.rng.bit_generator.state==state


def test_wrap_preserves_already_buffered_delayed_frames():
    p=SensorPipeline(3,3);r=np.full(len(BASE_RAYS),3.);pos=np.array([4.,5.,2.])
    original=p.scan(0.,pos,BASE_RAYS,r,np.eye(3),np.zeros(3));wrapped=ProbePipeline.wrap(p)
    observed=wrapped.scan(0.,pos,BASE_RAYS,r,np.eye(3),np.zeros(3))
    np.testing.assert_array_equal(original.ranges,observed.ranges)


def test_factory_preserves_baseline_reset_and_rejects_double_install():
    import pytest
    from echorescue_nav.room_uncertain_world import make_env as baseline
    from echorescue_nav.room_probe_sensor import make_env,install
    b=baseline();c=make_env()
    try:
        bo,_=b.reset(seed=44010000000);co,_=c.reset(seed=44010000000)
        np.testing.assert_array_equal(bo,co);np.testing.assert_array_equal(b.frame.ranges,c.frame.ranges)
        with pytest.raises(ValueError):install(c)
    finally:b.close();c.close()


def test_delayed_scan_never_receives_newer_probe_rays():
    p=ProbePipeline(3,3);p.base_delay=1;position=np.array([4.,5.,2.]);rotation=np.eye(3)
    expected={}
    for i in range(12):
        stamp=i*.1;ray=np.array([[np.cos(stamp),np.sin(stamp),0.]])
        expected[stamp]=ray.copy();frame=p.scan(stamp,position,np.vstack((BASE_RAYS,ray)),np.r_[np.full(len(BASE_RAYS),3.),2.],rotation,np.zeros(3))
        np.testing.assert_array_equal(frame.rays[len(BASE_RAYS):],expected[frame.stamp])
        assert frame.stamp<=stamp


def test_attention_rejects_future_dated_risks():
    q=SimpleNamespace(centre=np.array([7.,5.,2.]),stamp=.2,uncertain=True)
    assert not len(ProbeAttention().choose(.1,np.array([4.,5.,2.]),np.eye(3),[q],0.)[0])
