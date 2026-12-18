import numpy as np
from echorescue_nav.reveal_scenes import FAMILIES,make_scene
from echorescue_nav.dynamic_scenes import moving_collision
from echorescue_nav.stress_scenes import visibility_fraction

def test_varied_geometry_and_mission_conflicts_are_real():
    reference=[]
    for family in FAMILIES:
        for seed in range(20):
            s=make_scene(family,seed);hold=s.survey_hold_s;duration=np.linalg.norm(s.goal-s.start)/.75
            def p(t):return s.start+(s.goal-s.start)*np.clip((t-hold)/duration,0,1)
            assert any(moving_collision(p(t),p(t+.1),s.movers,t,t+.1) for t in np.arange(0,hold+duration,.1))
            v=visibility_fraction(s.start,s.movers[0].box(0),s.boxes)
            assert v<=.25 if not hold else v>=.5
            if not hold:reference.append(s.reference_reveal_distance_m)
    assert max(reference)-min(reference)>.5

def test_survey_hold_advances_physics_without_terminating_at_start():
    from echorescue_nav.reveal_env import RevealEnv
    e=RevealEnv('reoccluded_long');o,_=e.reset(seed=20);first=e.scene.movers[0].position(0).copy()
    for _ in range(40):o,r,t,tr,i=e.step(np.ones(3))
    assert not t and not tr and e.steps==40
    assert np.linalg.norm(e.pos-e.scene.start)<.3 and np.linalg.norm(e.scene.movers[0].position(4)-first)>.3
    assert np.allclose(e.control_goal,e.scene.start)

def test_physical_seen_hidden_seen_audit_requires_prior_tracking():
    from types import SimpleNamespace
    from echorescue_nav.reveal_scenes import RevealMetrics
    s=make_scene('reoccluded_long',7);a=RevealMetrics(s)
    m=s.movers[0];tracker=SimpleNamespace(tracks=[],is_static=lambda q:False)
    for t in np.arange(0,20,.1):
        pos=m.position(t);tracker.tracks=[SimpleNamespace(count=8,centre=pos)] if t<3 or t>13 else []
        a.update(s.start,pos,m.velocity(t),t,tracker)
    assert a.completed_gaps>=1 and a.max_gap_s>=6 and a.valid_tracked_gaps>=1

def test_reacquisition_read_only_audit_waits_for_confirmed_cluster():
    from types import SimpleNamespace
    from echorescue_nav.reveal_evidence import ReacquisitionAudit
    e=SimpleNamespace(shield=SimpleNamespace(tracker=SimpleNamespace(tracks=[],is_static=lambda q:False)));a=ReacquisitionAudit();p=np.array([4.,5.,2.])
    a.update(e,{'completed_reocclusions':1},10.,p);assert a.reacquired==0
    e.shield.tracker.tracks=[SimpleNamespace(count=3,centre=p.copy())];a.update(e,{'completed_reocclusions':1},10.4,p)
    assert a.reacquired==1 and np.isclose(a.max_delay,.4)
