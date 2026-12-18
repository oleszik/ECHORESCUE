from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_dense_probe_sensor import DenseAttention,make_env
from echorescue_nav.room_probe_sensor import BASE_RAYS,ProbePipeline
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation


def test_dense_phases_are_distinct_unit_rays_and_preempt_orphaned_source():
    a=DenseAttention();p=np.array([1.,5.,2.]);q=SimpleNamespace(centre=np.array([4.,5.,2.]),stamp=0.,uncertain=True)
    frames=[a.choose(i*.1,p,np.eye(3),[q],.1) for i in [1,2,3]]
    for rays,record in frames:
        assert rays.shape==(117,3) and record['probe_count']==117
        np.testing.assert_allclose(np.linalg.norm(rays,axis=1),1.)
    assert not np.array_equal(frames[0][0],frames[1][0])
    q2=SimpleNamespace(centre=np.array([1.,8.,2.]),stamp=.3,uncertain=True)
    _,record=a.choose(.4,p,np.eye(3),[q2],.1)
    assert record['target']==q2.centre.tolist() and 'preempted_target' in record


def test_no_oracle_fallback_and_stale_or_future_source_cannot_add_rays():
    a=DenseAttention();q=SimpleNamespace(centre=np.array([4.,5.,2.]),stamp=.2,uncertain=True)
    assert not len(a.choose(.1,np.zeros(3),np.eye(3),[q],0.)[0])
    assert not len(a.choose(.2,np.zeros(3),np.eye(3),[q],.36)[0])
    assert not len(DenseAttention().choose(.1,np.zeros(3),np.eye(3),[],0.)[0])


def test_dense_scan_preserves_baseline_noise_pose_rng_and_delayed_ray_identity():
    b=SensorPipeline(51001,3);c=ProbePipeline(51001,3);a=DenseAttention();rot=yaw_rotation(.3);extras={}
    for i in range(24):
        stamp=i*.1;p=np.array([4.,5.,2.]);bp=b.estimate(p,stamp);cp=c.estimate(p,stamp)
        q=SimpleNamespace(centre=np.array([7.,5.,2.]),stamp=stamp,uncertain=True)
        extra,_=a.choose(stamp,cp,rot,[q] if i%7 else [],0.);extras[stamp]=extra@rot.T
        ranges=np.linspace(1.,8.,len(BASE_RAYS))
        bf=b.scan(stamp,bp,BASE_RAYS,ranges,rot,np.zeros(3))
        cf=c.scan(stamp,cp,np.vstack((BASE_RAYS,extra)),np.r_[ranges,np.full(len(extra),3.)],rot,np.zeros(3))
        assert bf.stamp==cf.stamp
        np.testing.assert_array_equal(bf.position,cf.position)
        np.testing.assert_array_equal(bf.ranges,cf.ranges[:len(BASE_RAYS)])
        np.testing.assert_array_equal(bf.rays,cf.rays[:len(BASE_RAYS)])
        np.testing.assert_array_equal(cf.rays[len(BASE_RAYS):],extras[cf.stamp])
        assert b.rng.bit_generator.state==c.rng.bit_generator.state


def test_factory_reset_preserves_baseline_observation_and_dense_attention():
    from echorescue_nav.room_uncertain_world import make_env as baseline
    b=baseline();c=make_env()
    try:
        bo,_=b.reset(seed=44010000000);co,_=c.reset(seed=44010000000)
        np.testing.assert_array_equal(bo,co)
        np.testing.assert_array_equal(b.frame.ranges,c.frame.ranges)
        assert isinstance(c.probe_attention,DenseAttention)
    finally:b.close();c.close()
