import numpy as np
import pytest
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_probe_visibility import segment_distance,coverage_fields,map_forbidden_margin,assess_region


def frame(ranges=[5.]):return ScanFrame(0.,np.zeros(3),np.array([[1.,0.,0.]]),np.array(ranges),np.zeros(3))


def test_segments_do_not_clear_space_behind_an_occluder():
    d=segment_distance([[2.,.1,0.],[7.,0.,0.]],np.zeros(3),np.array([[1.,0.,0.]]),np.array([5.]))
    np.testing.assert_allclose(d,[.1,2.])


def test_dropout_and_max_range_do_not_certify_free_space():
    f=coverage_fields([[2.,0.,0.]],frame([10.]),0.,[],.25,pose_component_bound=0.,range_bound=0.)
    assert f['valid_rays']==0 and f['free_margin'][0]<0


def test_pose_range_and_delay_reduce_visibility_support():
    point=[[4.95,0.,0.]]
    clean=coverage_fields(point,frame(),0.,[],.25,pose_component_bound=0.,range_bound=0.)
    bounded=coverage_fields(point,frame(),.2,[],.25)
    assert clean['free_margin'][0]>0 and bounded['free_margin'][0]<0


def test_static_interior_is_forbidden_but_free_air_is_not():
    boxes=np.array([[[1.,1.,1.],[2.,2.,2.]]])
    values=map_forbidden_margin([[1.5,1.5,1.5],[3.,1.5,1.5]],boxes,.25)
    assert values[0]>0 and values[1]<0


def test_sparse_rays_cannot_clear_entire_source_region():
    result=assess_region([3,3,2],[.5,.5,.5],0.,frame(),.1,[],.01,pitch=.5)
    assert not result['whole_region_excluded'] and result['nominal_hole_witness'] is not None


def test_future_source_and_stale_measurement_rejected():
    with pytest.raises(ValueError):assess_region([3,3,2],[.5,.5,.5],.1,frame(),.1,[],.25)
    with pytest.raises(ValueError):coverage_fields([[1,0,0]],frame(),.36,[],.25)


def test_a_region_fully_inside_known_solid_is_excluded():
    boxes=np.array([[[3.,3.,-1.],[7.,7.,5.]]])
    result=assess_region([5,5,2],[.5,.5,.5],0.,frame(),0.,boxes,.01,pitch=.5)
    assert result['whole_region_excluded']


def test_extra_rays_cannot_reduce_same_snapshot_visibility_support():
    rng=np.random.default_rng(42);points=rng.uniform(-2,2,(30,3));base=frame();rays=np.vstack((base.rays,[[0,1,0]]));full=ScanFrame(0.,np.zeros(3),rays,np.array([5.,5.]),np.zeros(3))
    b=coverage_fields(points,base,0.,[],.25);c=coverage_fields(points,full,0.,[],.25)
    assert np.all(c['margin']>=b['margin']-1e-10)


def test_surface_correspondence_does_not_clear_hidden_actor():
    from scripts.benchmark_room_probe_visibility import cases
    rows=cases()
    assert all(r['source_surface_locations_matching']==r['source_surface_locations'] for r in rows)
    assert all(r['actor_centre_not_excluded'] and r['nominal_hole_margin_m']>0 for r in rows)
