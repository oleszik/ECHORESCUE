import json,hashlib
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import directions,raycast,room_boxes
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_prior import StaticPrior,load_manifest,MapObservation
from echorescue_nav.room_map_intervals import guaranteed_hits,IntervalMapObservation


def test_guaranteed_hit_covers_all_translation_corners():
    boxes=np.array([[[3.,-1.,-1.],[4.,1.,1.]]]);rays=directions(128,13);origin=np.zeros(3)
    upper,index=guaranteed_hits(origin,rays,boxes);guaranteed=index>=0
    assert guaranteed.any()
    for x in [-.06,.06]:
        for y in [-.06,.06]:
            for z in [-.06,.06]:
                actual=raycast(origin+[x,y,z],rays,boxes)
                assert np.all(actual[guaranteed]<=upper[guaranteed]+1e-8)


def test_grazing_hit_is_not_guaranteed():
    boxes=np.array([[[3.,-1.,-1.],[4.,1.,1.]]]);ray=np.array([[3.,.999,0.]]);ray/=np.linalg.norm(ray,axis=1)[:,None]
    assert raycast(np.zeros(3),ray,boxes)[0]<9.9
    assert guaranteed_hits(np.zeros(3),ray,boxes)[1][0]==-1


def test_unobservably_thin_box_cannot_revoke_trust():
    boxes=np.array([[[3.,-1.,-1.],[3.1,1.,1.]]])
    assert guaranteed_hits(np.zeros(3),np.array([[1.,0.,0.]]),boxes)[1][0]==-1


def test_deleted_solid_still_revokes_trust():
    boxes=room_boxes([10,10,4]);origin=np.array([4.,5.,2.]);rays=directions(128,13);ranges=raycast(origin,rays,boxes);ranges[600:650]+=.4
    check=IntervalMapObservation(StaticPrior('test','test',boxes));check.update(ScanFrame(stamp=0.,position=origin,offset=np.zeros(3),rays=rays,ranges=ranges))
    assert check.invalidated and not check.ready


def test_saved_grazing_wall_rejection_is_removed():
    # Immutable raw diagnostic input from the frozen v21 development seed.
    root=Path('experiments/room_interval_replay_1/observations.json')
    if not root.exists():raise AssertionError('Required development replay fixture missing')
    row=json.loads(root.read_text());manifest=Path('experiments/room_static_maps_1/manifest.json')
    prior=load_manifest(manifest,hashlib.sha256(manifest.read_bytes()).hexdigest(),row['seed'])
    old=MapObservation(prior);new=IntervalMapObservation(prior)
    for raw in row['frames']:
        frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in raw.items()})
        old.update(frame);new.update(frame)
    assert old.invalidated=={8}
    assert not new.invalidated and new.ready


def test_behind_surface_noise_allowance_does_not_widen_foreground_support():
    boxes=room_boxes([10,10,4]);origin=np.array([4.,5.,2.]);rays=directions(128,13);ranges=raycast(origin,rays,boxes)
    ranges[600]+=.08;ranges[601]-=.08
    check=IntervalMapObservation(StaticPrior('test','test',boxes));check.update(ScanFrame(stamp=0.,position=origin,offset=np.zeros(3),rays=rays,ranges=ranges))
    assert check.matched[600] and not check.matched[601]


def test_collision_envelope_is_expanded_and_survives_detection_loss():
    from types import SimpleNamespace
    from echorescue_nav.room_interval_safety import MappedShield
    boxes=room_boxes([10,10,4]);origin=np.array([4.,5.,2.]);rays=directions(128,13);ranges=raycast(origin,rays,boxes)
    prior=StaticPrior('test','test',boxes);frame=ScanFrame(stamp=0.,position=origin,offset=np.zeros(3),rays=rays,ranges=ranges)
    owner=SimpleNamespace(frame=frame,sensor_age=0.,estimated_pos=origin,prediction_acceleration=3.,proposed_control_plan=None)
    guard=MappedShield(owner,prior);guard.observe(np.zeros(3))
    assert guard.map_observation.ready
    expanded=boxes+np.array([[-.06]*3,[.06]*3])
    np.testing.assert_allclose(guard.forecast.map_boxes,expanded)
    np.testing.assert_array_equal(guard.forecast.after_detection_loss().map_boxes,expanded)
    assert guard.forecast.unknown_speed==.8


def test_interval_witness_rejects_foreground_but_accepts_behind_surface_noise():
    from echorescue_nav.room_interval_evaluation import valid_witness
    boxes=room_boxes([10,10,4]);origin=np.array([4.,5.,2.]);rays=directions(128,13)[600:608];ranges=raycast(origin,rays,boxes);prior=StaticPrior('test','test',boxes)
    p=dict(source_origin=origin.tolist(),source_rays=rays.tolist(),source_ranges=(ranges+.08).tolist(),supported=True,map_sha256='test',point_count=8)
    assert valid_witness(p,prior)
    p['source_ranges']=(ranges-.08).tolist()
    assert not valid_witness(p,prior)


def test_endpoint_outer_box_contains_random_admissible_programmes():
    from scripts.diagnose_room_map_reachability import endpoint_box
    from echorescue_nav.room_motion_forecast import MotionForecast
    from echorescue_nav.room_admission_forecast import AdmissionForecast
    rng=np.random.default_rng(20261204);position=np.array([5.,5.,2.]);velocity=np.array([.3,-.4,.1]);cap=.5
    engine=AdmissionForecast(MotionForecast(position,0.,np.empty((0,3)),[],[],3.,.8))
    controls=rng.uniform(-1,1,(256,18,3));controls*=cap/np.maximum(np.linalg.norm(controls,axis=2,keepdims=True),1.);controls[:,12:]=0
    result=engine.evaluate(controls,velocity);p=result.positions[:,-1];v=result.velocities[:,-1]
    for _ in range(6):p,v=engine.advance(p,v,np.zeros_like(v))
    lo,hi=endpoint_box(position,velocity,cap,3.)
    assert np.all(p>=lo-1e-10) and np.all(p<=hi+1e-10)
