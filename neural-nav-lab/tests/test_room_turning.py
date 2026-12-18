"""A retained failed development state has a feasible turning backup."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_timed_safety import TimedShield
from echorescue_nav.room_turning_safety import TurningShield
from test_room_timed import sensed


def test_retained_first_failure_is_recovered_without_lowering_certificate():
    s=json.loads(Path('experiments/room_timed_development_1/first_failure_snapshot.json').read_text())
    f=MotionForecast(s['position'],s['now'],np.array(s['points']),[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in s['risks']],[(q['stamp'],np.array(q['points'])) for q in s['hazards']],s['acceleration'])
    guards=[]
    for cls in [TimedShield,TurningShield]:
        e=sensed();g=cls(e);g.forecast=f;g.cap=.5;g.select(s['requested'],s['velocity']);guards.append(g)
    assert not guards[0].certified
    assert guards[1].certified and guards[1].last_clearance>=.65
    assert guards[1].plan_kind=='two_direction_backup'
    assert guards[1].terminal_speed<=.15 and np.max(np.abs(guards[1].selected_plan[-6:]))==0.


def test_expanded_search_is_not_needed_for_a_clear_valid_proposal():
    e=sensed(3.);e.proposed_control_plan=np.zeros((18,3));g=TurningShield(e);g.filter(np.zeros(3),np.zeros(3))
    assert g.certified and g.plan_kind=='submitted' and g.turning_searches==0
