"""Measured segments bridge sparse wall samples, never extrapolate or fill free gaps."""
import numpy as np
from echorescue_nav.room_background_surfaces_memory import SurfaceReferenceMemory
from test_room_timed import sensed


def reference():
    m=SurfaceReferenceMemory();p=np.array([[5.,y,z] for y in [4.5,5.5] for z in [1.,1.5,2.]])
    for i in range(3):m.learn(p,i*.1,[])
    return m


def patch(y=5.):return np.array([[5.,y,z] for z in [1.25,1.35,1.45,1.55,1.65,1.75]])


def test_sparse_wall_surface_is_supported_between_measured_endpoints():
    m=reference();assert m.support(patch(),.2)[0]==1.
    assert m.support(patch(),.1)[0]==0


def test_segments_do_not_extrapolate_or_match_a_nearby_parallel_surface():
    m=reference();assert m.support(patch(5.8),.2)[0]==0
    p=patch();p[:,0]+=.4;assert m.support(p,.2)[0]==0


def test_historical_free_rays_veto_an_interpolated_gap():
    m=reference();e=sensed(3.);e.frame.stamp=.3;e.frame.position[:]=[4.,5.,1.5]
    m.invalidate(e.frame,[],[],.3)
    assert m.support(patch(),.3)[0]<.9
