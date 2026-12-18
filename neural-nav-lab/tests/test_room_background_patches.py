"""Retained risks use their own observed surface, never nearby background."""
from types import SimpleNamespace
from collections import deque
import numpy as np
from echorescue_nav.room_background_patches_safety import PatchBackgroundShield
from echorescue_nav.room_provisional_robust_safety import RobustProvisionalShield
from test_room_background import points
from test_room_timed import sensed


def setup(monkeypatch,wall=5.,moving=False):
    e=sensed(3.);e.frame.stamp=1.;g=PatchBackgroundShield(e)
    q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.7]),stamp=.2,retained=True,uncertain=True,visible=False,observed_span=.2,velocity=np.zeros(3))
    state=SimpleNamespace(centre=q.centre.copy(),half=np.array([.2,.2,.7]),moving=moving,history=deque([(t,np.array([5.,5.])) for t in [0.,.1,.2]]))
    g.provisional_bank.states=[state]
    for i in range(3):g.background.learn(points(wall),i*.1,[])
    g.background_patches[(q.stamp,tuple(q.centre))]=points(5.)
    def risks(self,*args):self.provisional_hypotheses=[q];return [q]
    monkeypatch.setattr(RobustProvisionalShield,'_risk_tracks',risks)
    return e,g,q


def test_owned_patch_can_resolve_retained_static_surface(monkeypatch):
    e,g,q=setup(monkeypatch);r=g._risk_tracks(e.frame,1.,e.estimated_pos)
    assert not r and g.background_suppressed[0]['support_source']=='cached_observation'
    assert g.background_suppressed[0]['surface_observation_stamp']==.2


def test_nearby_wall_cannot_resolve_an_actor_patch(monkeypatch):
    e,g,q=setup(monkeypatch,wall=5.4);r=g._risk_tracks(e.frame,1.,e.estimated_pos)
    assert r==[q] and not g.background_suppressed


def test_known_motion_cannot_be_resolved_as_background(monkeypatch):
    e,g,q=setup(monkeypatch,moving=True);r=g._risk_tracks(e.frame,1.,e.estimated_pos)
    assert r==[q] and not g.background_suppressed
