"""Early caution, settlement, movement invalidation and observation gaps."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_provisional_tracking import ProvisionalBank

def track(stamp,x=5.,z=1.5,moving=False):
    return SimpleNamespace(centre=np.array([x,5.,z]),half=np.array([.2,.2,.7]),stamp=stamp,surface_motion=moving)

def test_first_compact_observation_is_uncertain_without_motion_confirmation():
    b=ProvisionalBank();r=b.update([track(0.)],[],0.,0.,np.array([3.,5.,2.]))
    assert len(r)==1 and r[0].uncertain and not r[0].retained and np.all(r[0].half>=[.5,.5,.4])

def test_static_object_settles_without_vertical_centroid_jitter_becoming_motion():
    b=ProvisionalBank()
    for i in range(20):r=b.update([track(i*.1,z=1.5+.2*np.sin(i))],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert not r and b.states[0].anchor is not None and not b.states[0].moving

def test_settled_object_is_reopened_when_its_position_changes():
    b=ProvisionalBank()
    for i in range(10):b.update([track(i*.1)],[],i*.1,i*.1,np.array([3.,5.,2.]))
    r=b.update([track(1.,x=5.25)],[],1.,1.,np.array([3.,5.,2.]))
    assert len(r)==1 and b.states[0].anchor is None

def test_observed_motion_is_not_cleared_by_a_subsequent_stationary_window():
    b=ProvisionalBank();b.update([track(0.,moving=True)],[],0.,0.,np.array([3.,5.,2.]))
    for i in range(1,20):r=b.update([track(i*.1)],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert r and b.states[0].moving

def test_missing_observations_retain_original_timestamp_and_then_expire():
    b=ProvisionalBank();b.update([track(0.)],[],0.,0.,np.array([3.,5.,2.]))
    r=b.update([],[],.3,.3,np.array([3.,5.,2.]));assert len(r)==1 and r[0].retained and r[0].stamp==0.
    assert not b.update([],[],.9,.9,np.array([3.,5.,2.]))

def test_duplicate_frames_cannot_fabricate_stationary_evidence():
    b=ProvisionalBank()
    for _ in range(20):r=b.update([track(0.)],[],0.,0.,np.array([3.,5.,2.]))
    assert len(b.states[0].history)==1 and r

def test_known_long_wall_span_can_remove_temporary_fragment_caution():
    b=ProvisionalBank()
    for i in range(5):r=b.update([track(i*.1)],[(0,5.,0.,10.,i*.1)],i*.1,i*.1,np.array([3.,5.,2.]))
    # Previously emitted hypotheses retain their original timestamp for <=0.8s.
    r=b.update([],[(0,5.,0.,10.,1.2)],1.2,1.2,np.array([3.,5.,2.]))
    assert not r
