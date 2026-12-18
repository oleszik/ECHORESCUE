"""Short measured walls are distinguished from compact object faces."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_provisional_wall_tracking import short_wall_spans,WallProvisionalBank
from echorescue_nav.room_provisional_wall_safety import WallProvisionalShield
from echorescue_nav.room_associated_safety import AssociatedShield
from test_room_provisional import track
from test_room_timed import sensed


def face(width):
    return np.array([[5.,y,z] for y in np.linspace(5.-width/2,5.+width/2,15) for z in np.linspace(.8,2.4,8)])


def test_a_compact_actor_face_cannot_supply_a_short_wall_span():
    assert not short_wall_spans(face(.5),0.)
    assert short_wall_spans(face(1.2),0.)


def test_wall_support_does_not_change_input_segments():
    b=WallProvisionalBank();original=[];b.extra_segments=short_wall_spans(face(1.2),0.)
    b.update([track(0.)],original,0.,0.,np.array([3.,5.,2.]))
    assert original==[]


def test_continuously_observed_wall_fragments_stop_generating_provisional_risks():
    b=WallProvisionalBank()
    for i in range(20):
        b.extra_segments=short_wall_spans(face(1.2),i*.1)
        q=track(i*.1);q.centre[1]+=.02*i
        r=b.update([q],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert not r


def test_wall_suppression_cannot_remove_an_inherited_motion_risk(monkeypatch):
    e=sensed(3.);g=WallProvisionalShield(e);q=track(0.);q.count=1
    inherited=SimpleNamespace(centre=q.centre.copy(),half=np.array([.3,.3,.7]),velocity=np.array([.3,0.,0.]),stamp=0.,uncertain=False,retained=False)
    monkeypatch.setattr(AssociatedShield,'_risk_tracks',lambda *args:[inherited])
    g.tracker=SimpleNamespace(tracks=[q],segments=[])
    result=g._risk_tracks(e.frame,0.,e.estimated_pos)
    assert any(p is inherited for p in result) and g.confirmed_count==1 and np.allclose(inherited.velocity,[.3,0.,0.])
