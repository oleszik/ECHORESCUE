"""Wall-fragment sampling jitter may settle; measured translation may not."""
import numpy as np
from echorescue_nav.room_provisional_settled_tracking import SettledProvisionalBank
from test_room_provisional import track


def test_static_centroid_sampling_jitter_settles_without_permanent_motion():
    b=SettledProvisionalBank()
    for i in range(25):
        q=track(i*.1,x=5.+.10*np.sin(i*1.1));r=b.update([q],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert not r and not b.states[0].moving and b.states[0].anchor is not None


def test_observed_translating_object_does_not_settle_despite_small_short_span():
    b=SettledProvisionalBank()
    for i in range(20):r=b.update([track(i*.1,x=5.+i*.01)],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert r and b.states[0].anchor is None


def test_settlement_does_not_relax_reopening_displacement():
    b=SettledProvisionalBank()
    for i in range(10):b.update([track(i*.1)],[],i*.1,i*.1,np.array([3.,5.,2.]))
    r=b.update([track(1.,x=5.20)],[],1.,1.,np.array([3.,5.,2.]))
    assert r and b.states[0].anchor is None
