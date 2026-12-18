from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_scenes import make_scene,FAMILIES,Mover,moving_collision
from echorescue_nav.dynamic_sensing import TemporalPlanner,MotionTracker,DynamicShield

def cloud_frame(x,stamp):
    points=np.array([[x,y,z] for y in [4.8,5.,5.2] for z in [1.,2.,3.]])
    origin=np.array([1.,5.,2.]);delta=points-origin;distance=np.linalg.norm(delta,axis=1)
    return ScanFrame(stamp,origin,delta/distance[:,None],distance,np.zeros(3))

def test_vacated_cells_clear_and_unobserved_hits_expire():
    p=TemporalPlanner();p.frame=cloud_frame(4.,0.);p.update(None,None,None);cell=tuple(p.cell([4,5,2]));assert p.occupied[cell]
    p.frame=cloud_frame(6.,.1);p.update(None,None,None);assert not p.occupied[cell] and p.cleared>0
    p.frame=cloud_frame(7.,4.);p.update(None,None,None);assert not p.occupied[tuple(p.cell([6,5,2]))]

def test_sensor_only_tracker_estimates_approaching_velocity():
    tracker=MotionTracker()
    for i in range(12):tracker.update(cloud_frame(5.-.04*i,i*.1))
    moving=[t for t in tracker.tracks if t.count>=3]
    assert moving and any(-.5<t.velocity[0]<-.25 for t in moving)

def test_independent_safety_escapes_incoming_object_even_for_zero_policy_command():
    env=SimpleNamespace(estimated_pos=np.array([3.,5.,2.]),sensor_age=0.,prediction_acceleration=3.)
    shield=DynamicShield(env)
    for i in range(10):
        env.frame=cloud_frame(4.7-.05*i,i*.1);shield.filter(np.zeros(3),np.zeros(3))
    action,intervened=shield.filter(np.zeros(3),np.zeros(3))
    assert intervened and np.linalg.norm(action)>0 and shield.escapes>0

def test_relative_sweep_detects_obstacle_crossing_stationary_vehicle():
    m=Mover(np.array([5,5,2.]),np.array([1.,0,0]),np.array([.2,.2,1.]),np.pi,-np.pi/2)
    assert moving_collision(np.array([5,5,2]),np.array([5,5,2]),[m],0,1)

def test_movers_conflict_with_unavoided_nominal_route():
    for family in FAMILIES:
        for seed in range(20):
            s=make_scene(family,seed);distance=np.linalg.norm(s.goal-s.start);duration=distance/.75
            conflict=False
            for t in np.arange(0,duration,.1):
                p=s.start+(s.goal-s.start)*min(t/duration,1);q=s.start+(s.goal-s.start)*min((t+.1)/duration,1)
                if moving_collision(p,q,s.movers,t,t+.1):conflict=True;break
            assert conflict,(family,seed)

def test_dynamic_training_resets_repeatedly_without_using_static_scene_names():
    from echorescue_nav.dynamic_env import DynamicEnv
    e=DynamicEnv(planned=True)
    for seed in [0,1,2]:
        obs,_=e.reset(seed=seed);assert obs.shape==(129,) and e.family in FAMILIES
        e.step(np.zeros(3))

def test_persistent_wall_plane_suppresses_visibility_induced_motion():
    tracker=MotionTracker()
    for i in range(8):
        x=np.r_[np.linspace(.2,3.0,6)+.03*i,np.linspace(7.,9.8,6)-.03*i]
        points=np.array([[a,5.,z] for a in x for z in [1.,2.,3.]])
        origin=np.array([5.,8.,2.]);delta=points-origin;d=np.linalg.norm(delta,axis=1)
        frame=ScanFrame(i*.1,origin,delta/d[:,None],d,np.zeros(3));tracker.update(frame)
    assert tracker.planes
    assert all(tracker.is_static(t) for t in tracker.tracks)
    assert not tracker.point_velocities(points,origin).any()

def test_dynamic_view_does_not_change_temporal_clock_actions_or_maps(tmp_path):
    from echorescue_nav.dynamic_env import DynamicEnv
    from echorescue_nav.dynamic_sensing import DynamicAgent
    from echorescue_nav.dynamic_view import DynamicFlightView
    class Model:
        def predict(self,o,deterministic=True):return np.clip(o[:3]*10-o[3:6],-1,1),None
    a=DynamicEnv();b=DynamicEnv();oa,_=a.reset(seed=3);ob,_=b.reset(seed=3);aa=DynamicAgent(Model());ab=DynamicAgent(Model());view=DynamicFlightView(ab,tmp_path/'view.json')
    for _ in range(20):
        ca=aa.act(oa,a.estimated_pos,a.goal,a.frame,a.sensor_age);cb=ab.act(ob,b.estimated_pos,b.goal,b.frame,b.sensor_age)
        assert np.array_equal(ca,cb) and np.array_equal(aa.planner.occupied,ab.planner.occupied)
        assert aa.planner.now==ab.planner.now
        view.publish(b,b.rotation,np.zeros(3),b.path,1,b.family)
        oa,*_=a.step(ca);ob,*_=b.step(cb)

def test_confirmed_structure_survives_expiry_but_yields_to_observed_free_space():
    from echorescue_nav.dynamic_structure import StructuralTemporalPlanner
    def frame(points,origin,stamp):
        points=np.array(points,float);origin=np.array(origin,float);d=points-origin;r=np.linalg.norm(d,axis=1)
        return ScanFrame(stamp,origin,d/r[:,None],r,np.zeros(3))
    p=StructuralTemporalPlanner();p.frame=frame([[x,5.125,z] for x in [2.125]+list(np.linspace(1,9,20)) for z in [1.125,2.125,3.125]],[5.125,8.125,2.125],0.)
    p.update(None,None,None);cell=tuple(p.cell([2.125,5.125,2.125]));assert p.occupied[cell] and p.structure[cell]
    p.frame=frame([[x,9.8,z] for x in np.linspace(1,9,20) for z in [1.125,2.125,3.125]],[5.125,8.125,2.125],4.)
    p.update(None,None,None);assert p.occupied[cell]
    p.frame=frame([[2.125,2.125,z] for z in [2.125]+list(np.linspace(1,3,10))],[2.125,8.125,2.125],4.1)
    p.update(None,None,None);assert not p.occupied[cell] and not p.structure[cell]

def test_compact_body_in_wall_gap_is_not_promoted_to_structure():
    from echorescue_nav.dynamic_structure import StructuralTemporalPlanner
    y=list(np.arange(.5,3.01,.5))+[2.125]+[4.5,5.125,5.6]+list(np.arange(7.,9.51,.5))
    points=np.array([[5.125,a,z] for a in y for z in [1.125,2.125,3.125]])
    origin=np.array([8.125,5.125,2.125]);delta=points-origin;distance=np.linalg.norm(delta,axis=1)
    p=StructuralTemporalPlanner();p.frame=ScanFrame(0.,origin,delta/distance[:,None],distance,np.zeros(3));p.update(None,None,None)
    assert p.structure[tuple(p.cell([5.125,2.125,2.125]))]
    assert not p.structure[tuple(p.cell([5.125,5.125,2.125]))]

def test_dynamic_safety_brakes_for_stale_or_invalid_state():
    e=SimpleNamespace(frame=cloud_frame(5.,0.),estimated_pos=np.array([1.,5.,2.]),sensor_age=.36)
    shield=DynamicShield(e);action,changed=shield.filter([.5,0,0],np.zeros(3));assert changed and not action.any()
    e.sensor_age=0.;assert not shield.filter([.5,0,0],[np.nan,0,0])[0].any()

def test_moving_body_in_static_wall_gap_keeps_its_velocity():
    from echorescue_nav.dynamic_gap_tracking import GapAwareTracker
    tracker=GapAwareTracker()
    for i in range(12):
        walls=[[x,5.,z] for x in list(np.arange(.5,3.01,.5))+list(np.arange(7.,9.51,.5)) for z in [1.,2.,3.]]
        body=[[x,5.3-.05*i,z] for x in [4.5,5.,5.5] for z in [1.,2.,3.]]
        points=np.array(walls+body);origin=np.array([5,2,2.]);delta=points-origin;d=np.linalg.norm(delta,axis=1)
        tracker.update(ScanFrame(i*.1,origin,delta/d[:,None],d,np.zeros(3)))
    candidates=[t for t in tracker.tracks if 4<t.centre[0]<6]
    assert candidates and any(not tracker.is_static(t) and t.velocity[1]<-.25 for t in candidates)

def test_gap_profile_expires_unseen_transient_without_erasing_confirmed_structure():
    from echorescue_nav.dynamic_gap_tracking import GapAwarePlanner
    p=GapAwarePlanner();p.frame=cloud_frame(4.,0.);p.update(None,None,None)
    cell=tuple(p.cell([4.,5.,2.]));assert p.occupied[cell] and not p.structure[cell]
    origin=np.array([1.,5.,2.]);points=np.array([[.5,y,z] for y in [4.8,5.,5.2] for z in [1.,2.,3.]])
    d=points-origin;distance=np.linalg.norm(d,axis=1)
    p.frame=ScanFrame(.7,origin,d/distance[:,None],distance,np.zeros(3));p.update(None,None,None)
    assert not p.occupied[cell] and p.cleared>0

def test_gap_tracker_uses_multiscan_translation_and_ignores_older_scan():
    from echorescue_nav.dynamic_gap_tracking import GapAwareTracker
    tracker=GapAwareTracker()
    for i in range(15):tracker.update(cloud_frame(5.-.04*i,i*.1))
    track=max(tracker.tracks,key=lambda t:t.count)
    assert -.45<track.velocity[0]<-.35 and abs(track.velocity[1])<.02
    before=track.velocity.copy();tracker.update(cloud_frame(2.,.5))
    assert np.isclose(tracker.last_stamp,1.4) and np.array_equal(track.velocity,before)

def test_gap_profile_display_preserves_temporal_maps_tracks_and_actions(tmp_path):
    from echorescue_nav.dynamic_gap_env import GapDynamicEnv
    from echorescue_nav.dynamic_gap_tracking import GapAwareAgent
    from echorescue_nav.dynamic_view import DynamicFlightView
    class Model:
        def predict(self,o,deterministic=True):return np.clip(o[:3]*10-o[3:6],-1,1),None
    a=GapDynamicEnv();b=GapDynamicEnv();oa,_=a.reset(seed=3012000000);ob,_=b.reset(seed=3012000000)
    aa=GapAwareAgent(Model());ab=GapAwareAgent(Model());view=DynamicFlightView(ab,tmp_path/'gap.json')
    for _ in range(20):
        ca=aa.act(oa,a.estimated_pos,a.goal,a.frame,a.sensor_age);cb=ab.act(ob,b.estimated_pos,b.goal,b.frame,b.sensor_age)
        assert np.array_equal(ca,cb) and np.array_equal(aa.planner.occupied,ab.planner.occupied)
        assert aa.planner.now==ab.planner.now
        view.publish(b,b.rotation,np.zeros(3),b.path,1,b.family)
        oa,*_=a.step(ca);ob,*_=b.step(cb)
        assert np.array_equal(a.pos,b.pos)

def test_recovery_watchdog_preserves_new_policy_progress_and_brakes_on_stale_input():
    from echorescue_nav.dynamic_recovery import RecoveryAgent
    from echorescue_nav.dynamic_gap_tracking import GapAwareAgent
    class Model:
        def __init__(self,value):self.value=value
        def predict(self,o,deterministic=True):return np.array([self.value,0.,0.]),None
    a=RecoveryAgent.__new__(RecoveryAgent);a.models=[Model(.1),Model(.2),Model(.3)]
    GapAwareAgent.__init__(a,a.models[0]);a.model_index=0;a.policy_switches=0;a.best_distance=np.inf;a.progress_stamp=None;a.visited_cells=set()
    goal=np.array([8.,5.,2.]);obs=np.zeros(129,np.float32)
    def act(x,stamp,age=0.):return a.act(obs,np.array([x,5.,2.]),goal,cloud_frame(5.,stamp),age)
    act(1.1,0.);act(2.1,10.);act(1.1,31.)
    assert a.model_index==1 and a.policy_switches==1
    act(1.5,46.);act(1.5,56.)
    assert a.model_index==1 and a.policy_switches==1
    assert not act(1.5,200.,.36).any() and a.policy_switches==1

def test_recovery_rejects_modified_auxiliary_weights(monkeypatch):
    import pytest
    from pathlib import Path
    from echorescue_nav.dynamic_recovery import RecoveryAgent
    original=Path.read_bytes
    monkeypatch.setattr(Path,'read_bytes',lambda p:b'modified policy' if p.name=='recovery_seed0.zip' else original(p))
    with pytest.raises(ValueError,match='Recovery policy checksum mismatch'):RecoveryAgent(None)

def test_measured_route_keeps_real_hits_without_fabricating_future_hard_walls():
    from echorescue_nav.dynamic_measured import MeasuredPlanner
    from echorescue_nav.dynamic_sensing import Track
    p=MeasuredPlanner();p.frame=cloud_frame(4.,0.);p.update(None,None,None)
    p.tracker.tracks=[Track(np.array([7.,5.,2.]),np.array([.4,.4,1.]),np.array([.5,0.,0.]),0.,5)]
    grid=p.blocked(np.array([1.,5.,2.]));assert grid[tuple(p.cell([4.,5.,2.]))]
    assert not grid[tuple(p.cell([7.5,5.,2.]))]

def test_measured_profile_retains_independent_incoming_motion_escape():
    from echorescue_nav.dynamic_gap_tracking import GapAwareShield
    e=SimpleNamespace(estimated_pos=np.array([3.,5.,2.]),sensor_age=0.,prediction_acceleration=3.)
    shield=GapAwareShield(e)
    for i in range(12):
        e.frame=cloud_frame(4.7-.05*i,i*.1);action,changed=shield.filter(np.zeros(3),np.zeros(3))
    assert changed and np.linalg.norm(action)>0 and shield.escapes>0

def test_dynamic_runtime_refuses_unqualified_candidate(tmp_path):
    import pytest,json
    from echorescue_nav.dynamic_model import load_dynamic
    (tmp_path/'candidate.json').write_text(json.dumps({'status':'cpu_gate_failed'}))
    with pytest.raises(ValueError,match='qualification'):load_dynamic(tmp_path)
