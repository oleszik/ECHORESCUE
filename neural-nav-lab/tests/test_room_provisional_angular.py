"""Sparse grazing-angle samples retain the same structural span evidence."""
import numpy as np
from echorescue_nav.room_provisional_angular_tracking import angular_wall_spans
from echorescue_nav.room_provisional_wall_tracking import short_wall_spans


def test_sparse_stub_samples_are_not_split_at_an_unrealistic_beam_gap():
    p=np.array([[3.,y,z] for y in [8.4,9.1,9.8] for z in [1.,2.,3.]])
    assert not short_wall_spans(p,0.)
    spans=angular_wall_spans(p,0.)
    assert any(axis==0 and hi-lo>=1.3 for axis,value,lo,hi,stamp in spans)


def test_a_compact_face_is_not_mistaken_for_a_wall_stub():
    p=np.array([[3.,y,z] for y in np.linspace(4.75,5.25,8) for z in [1.,2.,3.]])
    assert not angular_wall_spans(p,0.)
