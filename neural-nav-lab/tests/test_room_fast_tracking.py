"""Full measured tracker state must remain bit-identical, including ordering."""
import json
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_surface_tracking import GapAwareTracker as LegacyTracker
from echorescue_nav.room_fast_surface_tracking import GapAwareTracker as FastTracker
from echorescue_nav.room_face_strict_safety import StrictFaceBackgroundShield
from echorescue_nav.room_fast_safety import FastStrictFaceShield

def state(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,np.generic):return value.item()
    if isinstance(value,(list,tuple,deque)):return [state(x) for x in value]
    if isinstance(value,dict):return {k:state(v) for k,v in value.items()}
    if hasattr(value,'__dict__'):return state(vars(value))
    return value

def test_saved_startup_tracker_states_are_exactly_equal():
    rows=json.loads(Path('experiments/room_background_replay_fixture_1/observations.json').read_text())['records']
    a,b=LegacyTracker(),FastTracker()
    for r in rows:
        f=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in r['frame'].items()})
        a.update(f);b.update(f)
        assert state(a)==state(b)

def test_fast_guard_dispatch_and_freshness_reset_preserve_behavior():
    rows=json.loads(Path('experiments/room_background_replay_fixture_1/observations.json').read_text())['records']
    plans=json.loads(Path('experiments/room_background_replay_fixture_1/selected-plans.json').read_text())
    envs=[SimpleNamespace(frame=None,sensor_age=0.,estimated_pos=np.zeros(3),prediction_acceleration=3.,proposed_control_plan=None) for _ in range(2)]
    guards=[StrictFaceBackgroundShield(envs[0]),FastStrictFaceShield(envs[1])]
    for r,plan in zip(rows,plans):
        for e,g in zip(envs,guards):
            e.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in r['frame'].items()});e.sensor_age=r['sensor_age'];e.estimated_pos=np.array(r['estimated_position']);e.proposed_control_plan=np.array(plan)
            g.filter(r['requested'],r['velocity'])
        a,b=guards
        assert isinstance(b.tracker,FastTracker)
        assert state(a.tracker)==state(b.tracker)
        np.testing.assert_array_equal(a.selected_plan,b.selected_plan)
        assert a.certified==b.certified and a.admission_kind==b.admission_kind
    # The reset constructor is in the new observation override, not a global
    # monkey patch. Guard and planner still own separate tracker instances.
    for e,g in zip(envs,guards):e.sensor_age=1.;g.observe(np.zeros(3))
    for e,g in zip(envs,guards):e.sensor_age=0.;g.observe(np.zeros(3))
    assert isinstance(guards[1].tracker,FastTracker)
    assert state(guards[0].tracker)==state(guards[1].tracker)

def test_observation_algorithm_ast_is_unchanged():
    import ast,inspect,textwrap
    from echorescue_nav.room_coherent_safety import RoomCoherentShield
    from echorescue_nav.room_fast_safety import FastCoherentShield
    def tree(method):return ast.dump(ast.parse(textwrap.dedent(inspect.getsource(method))),include_attributes=False)
    assert tree(RoomCoherentShield.observe)==tree(FastCoherentShield.observe)
