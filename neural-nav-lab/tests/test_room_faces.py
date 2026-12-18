"""Face histories cannot use adjacent walls, duplicate scans or moving surfaces."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_face_memory import FaceEvidence
from echorescue_nav.room_face_safety import FaceBackgroundShield
from echorescue_nav.room_background_patches_safety import PatchBackgroundShield
from echorescue_nav.robust_sensing import ScanFrame


def face():
    return np.array([[5., y, z] for y in [4.8, 5., 5.2] for z in [1., 1.5, 2.]])


def test_distinct_scans_and_stationary_face_span_required():
    m=FaceEvidence();p=face()
    for i in range(10):m.observe(p, 0., [])
    assert m.support(p, 1.)[0]==0
    for t in [.1,.2,.3]:m.observe(p,t,[])
    assert m.support(p,.3)[0]==0
    for t in [.4,.5,.6,.7,.8]:m.observe(p,t,[])
    ratio,w=m.support(p,.75)
    assert ratio==1 and w['mature']==.7 and w['scans']==8


def test_normal_motion_is_not_stationarity():
    m=FaceEvidence();p=face()
    for t in np.arange(10)*.1:m.observe(p+[t*.3,0,0],t,[])
    assert m.support(p+[.27,0,0],1.)[0]==0


def test_tangent_motion_is_not_stationarity():
    m=FaceEvidence();p=face()
    for t in np.arange(10)*.1:m.observe(p+[0,t*.4,0],t,[])
    assert m.support(p+[0,.36,0],1.)[0]==0


def test_nearby_wall_cannot_replace_original_object_face():
    m=FaceEvidence();p=face()
    for t in np.arange(10)*.1:m.observe(p+[.2,0,0],t,[])
    assert m.support(p,1.)[0]==0


def test_mixed_face_with_unverified_points_is_not_retired():
    m=FaceEvidence();p=face()
    for t in np.arange(10)*.1:m.observe(p,t,[])
    mixed=np.vstack([p,p[:3]+[.3,.3,0]])
    assert m.support(mixed,1.)[0]==0


def test_motion_risk_invalidates_historical_face_evidence():
    m=FaceEvidence();p=face()
    for t in np.arange(9)*.1:m.observe(p,t,[])
    assert m.support(p,.8)[0]==1
    risk=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.7]),stamp=.9)
    m.observe(p,.9,[risk])
    assert m.support(p,.9)[0]==0


def test_stale_face_observations_cannot_retire_a_retained_risk():
    m=FaceEvidence();p=face()
    for t in np.arange(9)*.1:m.observe(p,t,[])
    assert m.support(p,1.1)[0]==0


def test_observed_free_ray_vetoes_face_history():
    m=FaceEvidence();p=face()
    origin=np.array([3.,5.,1.5]);rays=p-origin;rays/=np.linalg.norm(rays,axis=1)[:,None]
    # Two distinct, close directions see beyond every old face point.
    rays=np.repeat(rays,2,axis=0);frame=SimpleNamespace(position=origin,offset=np.zeros(3),rays=rays,ranges=np.full(len(rays),8.))
    for t in np.arange(9)*.1:m.observe(p,t,[],frame)
    assert m.support(p,.8)[0]==0


def test_max_range_dropout_is_not_proof_of_free_space():
    m=FaceEvidence();p=face();origin=np.array([3.,5.,1.5]);rays=p-origin;rays/=np.linalg.norm(rays,axis=1)[:,None]
    frame=SimpleNamespace(position=origin,offset=np.zeros(3),rays=rays,ranges=np.full(len(rays),10.))
    for t in np.arange(9)*.1:m.observe(p,t,[],frame)
    assert m.support(p,.8)[0]==1


def test_saved_startup_passes_without_retiring_the_unverified_corner():
    root=Path('experiments/room_background_replay_fixture_1');rows=json.loads((root/'observations.json').read_text())['records'];plans=json.loads((root/'selected-plans.json').read_text());bad=[]
    e=SimpleNamespace(prediction_acceleration=3.,frame=None,sensor_age=0.,estimated_pos=np.zeros(3),proposed_control_plan=None);g=FaceBackgroundShield(e)
    for r,plan in zip(rows,plans):
        e.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in r['frame'].items()});e.estimated_pos=np.array(r['estimated_position']);e.sensor_age=r['sensor_age'];e.proposed_control_plan=np.array(plan);g.filter(r['requested'],r['velocity'])
        if not g.certified:bad.append(r['step'])
    assert bad==[]
    assert any(np.linalg.norm(q.centre[:2]-[2.98493142,1.36341332])<1e-6 for q in g.provisional_hypotheses)
    assert any('face_evidence' in q for q in g.background_suppressed)


def test_inherited_risk_cannot_be_removed_by_face_memory(monkeypatch):
    from test_room_timed import sensed
    e=sensed(3.);g=FaceBackgroundShield(e)
    q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.7]),stamp=0.,uncertain=True,retained=True)
    def parent(self,*args):self.provisional_hypotheses=[];return [q]
    monkeypatch.setattr(PatchBackgroundShield,'_risk_tracks',parent)
    assert g._risk_tracks(e.frame,.8,e.estimated_pos)==[q]


def test_known_moving_provisional_risk_cannot_be_removed(monkeypatch):
    from test_room_timed import sensed
    e=sensed(3.);g=FaceBackgroundShield(e)
    q=SimpleNamespace(centre=np.array([5.,5.,1.5]),half=np.array([.5,.5,.7]),stamp=0.,uncertain=True,retained=True)
    g.provisional_bank.states=[SimpleNamespace(centre=q.centre,moving=True)]
    def parent(self,*args):self.provisional_hypotheses=[q];return [q]
    monkeypatch.setattr(PatchBackgroundShield,'_risk_tracks',parent)
    monkeypatch.setattr(g.face_evidence,'support',lambda *args:(1.,dict(mature=.7)))
    assert g._risk_tracks(e.frame,.8,e.estimated_pos)==[q]
