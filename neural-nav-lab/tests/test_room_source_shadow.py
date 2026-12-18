import numpy as np
from types import SimpleNamespace
import pytest
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_source_shadow import BodyEnvelope,SourceShadowAdmission,build_shadow,provisional_indices


def sample():
    q=Risk(np.array([4.,0.,2.]),np.array([.5,.5,.5]),np.zeros(3),0.,True,False)
    f=MotionForecast([1,1,2],0.,np.array([[2.,0.,0.]]),[q,q],[(0.,np.array([[0.,3.,2.]]))],3.,.8)
    body=BodyEnvelope(np.array([4.,0.,2.]),np.array([.15,.15,.1]),0.,'thin')
    return f,body


def test_general_unknown_mode_is_exact_original_forecast():
    f,b=sample();assert build_shadow(f,{1:[b]}) is f
    x=np.array([[1.,2.,2.],[3.,1.,2.]])
    for a,c in zip(SourceShadowAdmission(f).bounds(x,1.),SourceShadowAdmission(build_shadow(f,{1:[b]})).bounds(x,1.)):np.testing.assert_array_equal(a,c)


def test_duplicate_parent_risk_is_preserved_when_suffix_is_replaced():
    f,b=sample();extra=SimpleNamespace(**vars(f.tracks[-1]));indices=provisional_indices(f,[extra]);assert indices==[1]
    s=build_shadow(f,{indices[0]:[b]},declared_library=True,provisional=[f.tracks[-1]])
    assert len(s.tracks)==1 and s.tracks[0] is f.tracks[0] and len(s.bodies)==1


def test_raw_points_cloud_hazards_and_unknown_speed_are_unchanged():
    f,b=sample();s=build_shadow(f,{1:[b]},declared_library=True,provisional=[f.tracks[-1]])
    assert s.point_tree is f.point_tree and s.hazard_trees is f.hazard_trees and s.points is f.points and s.unknown_speed==.8


def test_detection_loss_ages_source_and_preserves_every_body():
    f,b=sample();s=build_shadow(f,{1:[b]},declared_library=True,provisional=[f.tracks[-1]],loss_policy='preserve_source_geometry');loss=s.after_detection_loss()
    assert len(loss.bodies)==1 and loss.bodies[0].stamp==-.1 and loss.unknown_speed==.8
    p=np.array([[2.,1.,2.]])
    assert loss.source_bounds(p,1.)[0]<=s.source_bounds(p,1.)[0]


def test_empty_shape_set_cannot_delete_a_risk():
    f,_=sample()
    with pytest.raises(ValueError):build_shadow(f,{1:[]},declared_library=True,provisional=[f.tracks[-1]])


def test_inherited_loss_floor_is_kept_as_separate_control():
    f,b=sample();a=build_shadow(f,{1:[b]},declared_library=True,provisional=[f.tracks[-1]],loss_policy='inherited_floor').after_detection_loss();c=build_shadow(f,{1:[b]},declared_library=True,provisional=[f.tracks[-1]],loss_policy='preserve_source_geometry').after_detection_loss();p=np.array([[2.,1.,2.]])
    assert a.source_bounds(p,1.)[0]<=c.source_bounds(p,1.)[0]


def test_protected_parent_index_cannot_be_substituted():
    f,b=sample()
    with pytest.raises(ValueError):build_shadow(f,{0:[b]},declared_library=True,provisional=[f.tracks[-1]])


def test_thin_body_still_constrains_admission_after_substitution():
    q=Risk(np.array([4.,4.,2.]),np.array([.5,.5,.5]),np.zeros(3),0.,True,False)
    f=MotionForecast([1,1,2],0.,np.empty((0,3)),[q],[],3.,.8);b=BodyEnvelope(q.centre,np.array([.015,.01,.1]),0.,'thin')
    s=build_shadow(f,{0:[b]},declared_library=True,provisional=[q]);normal,loss=SourceShadowAdmission(s).bounds(np.array([[4.,4.,2.]]),0.)
    assert normal[0]<0 and loss[0]<0 and len(s.bodies)==1


def test_future_source_envelope_cannot_be_applied_early():
    f,b=sample();future=BodyEnvelope(b.centre,b.half,1.,'thin')
    with pytest.raises(ValueError):build_shadow(f,{1:[future]},declared_library=True,provisional=[f.tracks[-1]])


def test_confirmed_track_cannot_be_substituted_even_in_suffix():
    q=Risk(np.array([4.,4.,2.]),np.array([.5,.5,.5]),np.zeros(3),0.,False,False);f=MotionForecast([1,1,2],0.,np.empty((0,3)),[q],[],3.,.8)
    b=BodyEnvelope(q.centre,np.array([.1,.1,.1]),0.,'thin')
    with pytest.raises(ValueError):build_shadow(f,{0:[b]},declared_library=True,provisional=[q])
