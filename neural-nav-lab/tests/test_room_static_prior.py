import hashlib,json
from pathlib import Path
import numpy as np
import pytest
from echorescue_nav.geometry import directions,raycast,room_boxes
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_prior import StaticPrior,MapObservation,expected_hits,load_manifest
from echorescue_nav.room_map_forecast import MapForecast


def scene(bias=None,boxes=None):
    boxes=room_boxes([10,10,4]) if boxes is None else boxes
    rays=directions(128,13);origin=np.array([4.,5.,2.])
    prior=StaticPrior('test','test',boxes)
    frame=ScanFrame(stamp=0.,position=origin+(np.zeros(3) if bias is None else bias),offset=np.zeros(3),rays=rays,ranges=raycast(origin,rays,boxes))
    return prior,frame


def test_expected_hits_match_reference():
    prior,frame=scene()
    np.testing.assert_allclose(expected_hits(frame.position,frame.rays,prior.boxes)[0],frame.ranges)


def test_registration_and_large_translation_rejection():
    prior,frame=scene(np.array([.03,-.02,.01]));check=MapObservation(prior);check.update(frame)
    assert check.ready
    np.testing.assert_allclose(check.bias,[.03,-.02,.01],atol=1e-8)
    prior,frame=scene(np.array([.4,0.,0.]));check=MapObservation(prior);check.update(frame)
    assert not check.ready


def test_foreground_returns_are_not_map_supported():
    prior,frame=scene();ranges=frame.ranges.copy();ranges[600:650]-=.4
    check=MapObservation(prior);check.update(ScanFrame(stamp=0.,position=frame.position,offset=frame.offset,rays=frame.rays,ranges=ranges))
    assert not check.matched[600:650].any()


def test_free_space_contradiction_revokes_map():
    prior,frame=scene();ranges=frame.ranges.copy();ranges[600:650]+=.4
    check=MapObservation(prior);check.update(ScanFrame(stamp=0.,position=frame.position,offset=frame.offset,rays=frame.rays,ranges=ranges))
    assert check.invalidated and not check.ready


def test_mapped_solid_survives_detection_loss_without_raw_points():
    boxes=np.array([[[1.,1.,1.],[2.,2.,2.]]]);forecast=MapForecast(np.zeros(3),0.,np.empty((0,3)),[],[],3.,.8,boxes)
    for value in [forecast,forecast.after_detection_loss()]:
        assert value.point_tree.query([1.5,1.5,1.5])[0]==0
        assert value.point_tree.query([3.,1.5,1.5])[0]==1
        assert value.unknown_speed==.8


def test_fingerprint_mismatch_rejected():
    path=Path('experiments/room_static_maps_1/manifest.json')
    with pytest.raises(ValueError,match='fingerprint'):load_manifest(path,'0'*64,44010000000)
    digest=hashlib.sha256(path.read_bytes()).hexdigest()
    prior=load_manifest(path,digest,44010000000)
    assert not prior.boxes.flags.writeable


def test_coincident_false_map_is_not_observable_from_one_scan():
    # A hash cannot certify survey truth. A stopped actor exactly coincident
    # with a declared solid produces the same scan as a real static solid.
    boxes=np.concatenate([room_boxes([10,10,4]),np.array([[[6.,4.,.8],[6.5,6.,3.2]]])])
    prior,frame=scene(boxes=boxes);check=MapObservation(prior);check.update(frame)
    assert check.ready


def test_independent_witness_rejects_foreground_patch():
    from echorescue_nav.room_map_evaluation import valid_witness
    prior,frame=scene();indices=np.arange(600,608)
    proof=dict(source_origin=frame.position.tolist(),source_rays=frame.rays[indices].tolist(),source_ranges=frame.ranges[indices].tolist(),supported=True,map_sha256=prior.sha256,point_count=8)
    assert valid_witness(proof,prior)
    proof['source_ranges']=(frame.ranges[indices]-.4).tolist()
    assert not valid_witness(proof,prior)


@pytest.mark.parametrize('moving',[False,True])
def test_parent_risks_preserved_and_moving_latch_blocks_retirement(monkeypatch,moving):
    from types import SimpleNamespace
    from echorescue_nav.room_map_safety import MappedShield
    from echorescue_nav.room_fast_safety import FastStrictFaceShield
    prior,frame=scene()
    q=SimpleNamespace(centre=np.array([0.,5.,2.]),stamp=0.,retained=False,uncertain=True)
    protected=SimpleNamespace(centre=q.centre.copy(),stamp=0.,retained=False,uncertain=False)
    state=SimpleNamespace(centre=q.centre.copy(),half=np.array([.5,2.,1.4]),moving=moving)
    def baseline(self,*args):
        self.provisional_hypotheses=[q]
        return [protected,q]
    monkeypatch.setattr(FastStrictFaceShield,'_risk_tracks',baseline)
    shield=MappedShield.__new__(MappedShield);shield.static_prior=prior;shield.map_observation=MapObservation(prior);shield.map_proofs={};shield.provisional_bank=SimpleNamespace(states=[state])
    risks=shield._risk_tracks(frame,0.,frame.position)
    assert any(r is protected for r in risks)
    assert any(r is q for r in risks)==moving
    assert bool(shield.map_retired)==(not moving)
