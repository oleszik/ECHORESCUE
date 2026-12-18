"""Measured references mature once per scan and cannot erase moving risks."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_background_memory import SurfaceMemory
from echorescue_nav.room_background_safety import BackgroundShield
from echorescue_nav.room_associated_safety import AssociatedShield
from test_room_timed import sensed

def points(x=5.):return np.array([[x,y,z] for y in np.linspace(4.8,5.2,6) for z in [1.,1.5,2.]])

def test_duplicate_frames_cannot_mature_a_reference():
    m=SurfaceMemory()
    for _ in range(10):m.learn(points(),0.,[])
    assert m.tree is None
    m.learn(points(),.1,[]);m.learn(points(),.2,[])
    assert m.support(points(),.2)[0]>.9 and m.support(points(),.1)[0]==0

def test_visible_unknown_objects_do_not_teach_their_own_background():
    m=SurfaceMemory();q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.5]))
    for i in range(10):m.learn(points(),i*.1,[q])
    assert not m.cells

def test_motion_evidence_invalidates_a_measured_reference():
    m=SurfaceMemory()
    for i in range(3):m.learn(points(),i*.1,[])
    e=sensed(3.);q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.5]),stamp=.2)
    m.invalidate(e.frame,[q],[],.2);assert m.tree is None

def test_memory_support_requires_vertical_extent_and_observed_age():
    m=SurfaceMemory()
    for i in range(3):m.learn(points(),i*.1,[])
    assert m.support(points(),.2)[0]>.9
    assert m.support(points()[::3],.2)[0]==0

def test_background_filter_cannot_remove_an_inherited_risk(monkeypatch):
    e=sensed(3.);g=BackgroundShield(e)
    for i in range(3):g.background.learn(points(),i*.1,[])
    q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.3,.3,.7]),velocity=np.array([.3,0.,0.]),stamp=.2,uncertain=False,retained=False)
    monkeypatch.setattr(AssociatedShield,'_risk_tracks',lambda *args:[q])
    g.tracker=SimpleNamespace(tracks=[],segments=[])
    result=g._risk_tracks(e.frame,.2,e.estimated_pos)
    assert any(p is q for p in result) and g.confirmed_count==1


def test_two_valid_free_rays_clear_old_occupied_reference():
    m=SurfaceMemory();p=np.array([[6.,5.,2.]])
    for i in range(3):m.learn(p,i*.1,[])
    e=sensed(3.);m.invalidate(e.frame,[],[],.3)
    assert not m.cells


def test_actual_hit_does_not_clear_a_still_occupied_reference():
    m=SurfaceMemory();p=np.array([[6.,5.,2.]])
    for i in range(3):m.learn(p,i*.1,[])
    e=sensed(1.);m.invalidate(e.frame,[],[],.3)
    assert m.cells
