"""Existing measured structural spans are not recast as unknown movers."""
import numpy as np
from echorescue_nav.room_provisional_temporal_tracking import TemporalProvisionalBank
from test_room_provisional_stable import track


def test_legacy_measured_wall_is_respected_on_first_observation():
    b=TemporalProvisionalBank();r=b.update([track(0.)],[(0,5.,0.,10.,0.)],0.,0.,np.array([3.,5.,2.]))
    assert not r


def test_compact_object_outside_measured_wall_span_stays_provisional():
    b=TemporalProvisionalBank();r=b.update([track(0.)],[(0,5.,0.,2.,0.)],0.,0.,np.array([3.,5.,2.]))
    assert r


def test_surface_motion_evidence_cannot_be_exempted_as_a_wall_fragment():
    b=TemporalProvisionalBank();r=b.update([track(0.,moving=True)],[(0,5.,0.,10.,0.)],0.,0.,np.array([3.,5.,2.]))
    assert r
