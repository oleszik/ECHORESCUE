"""Visible unknowns cannot be reclassified as background by any ancestor."""
from collections import deque
from types import SimpleNamespace
import numpy as np
import test_room_faces
from test_room_timed import sensed
from echorescue_nav.room_background_patches_safety import PatchBackgroundShield
from echorescue_nav.room_face_strict_safety import StrictFaceBackgroundShield

def test_strict_saved_startup_keeps_the_unverified_corner(monkeypatch):
    monkeypatch.setattr(test_room_faces,'FaceBackgroundShield',StrictFaceBackgroundShield)
    test_room_faces.test_saved_startup_passes_without_retiring_the_unverified_corner()

def test_visible_object_is_restored_even_if_ancestor_calls_it_background(monkeypatch):
    e=sensed(3.);g=StrictFaceBackgroundShield(e)
    q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.7]),stamp=0.,uncertain=True,retained=False,visible=True)
    g.provisional_bank.emitted=[q]
    def parent(self,*args):self.provisional_hypotheses=[];self.background_suppressed=[dict(centre=q.centre.tolist())];return []
    monkeypatch.setattr(PatchBackgroundShield,'_risk_tracks',parent)
    assert g._risk_tracks(e.frame,.8,e.estimated_pos)==[q]
    assert not g.background_suppressed and g.provisional_count==1

def test_motion_latch_blocks_retained_face_retirement(monkeypatch):
    e=sensed(3.);g=StrictFaceBackgroundShield(e)
    q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.7]),stamp=0.,uncertain=True,retained=True,visible=False)
    g.provisional_bank.emitted=[q];g.provisional_bank.states=[SimpleNamespace(centre=q.centre,moving=True)]
    def parent(self,*args):self.provisional_hypotheses=[];return []
    monkeypatch.setattr(PatchBackgroundShield,'_risk_tracks',parent)
    monkeypatch.setattr(g.face_evidence,'support',lambda *args:(1.,dict(mature=.7)))
    assert g._risk_tracks(e.frame,.8,e.estimated_pos)==[q]
