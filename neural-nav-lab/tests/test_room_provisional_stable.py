"""Weak surface changes are not permanent motion labels on static clutter."""
import numpy as np
from echorescue_nav.room_provisional_stable_tracking import StableProvisionalBank
from test_room_provisional import track as legacy_track

def track(*args,**kwargs):
    q=legacy_track(*args,**kwargs);q.count=1;q.history=[];return q


def test_weak_surface_evidence_can_settle_when_measured_position_is_static():
    b=StableProvisionalBank()
    for i in range(20):r=b.update([track(i*.1,moving=True,z=1.5+.2*np.sin(i))],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert not r and not b.states[0].moving and b.states[0].anchor is not None


def test_first_new_object_is_still_immediately_uncertain():
    b=StableProvisionalBank();r=b.update([track(0.)],[],0.,0.,np.array([3.,5.,2.]))
    assert r and r[0].uncertain


def test_confirmed_motion_is_retained_across_a_later_stationary_window():
    b=StableProvisionalBank()
    for i in range(12):
        q=track(i*.1,x=5.+i*.03,moving=True);q.count=i+1;q.history=[(j*.1,np.array([5.+j*.03,5.,1.5])) for j in range(i+1)]
        r=b.update([q],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert b.states[0].moving
    for i in range(12,25):r=b.update([track(i*.1,x=5.33)],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert r and b.states[0].moving
