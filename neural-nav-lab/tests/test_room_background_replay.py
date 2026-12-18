"""The retained startup refusal is solved without deleting collision points."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_background_safety import BackgroundShield
from echorescue_nav.room_provisional_robust_safety import RobustProvisionalShield


def test_saved_startup_stays_certified_with_background_reference():
    root=Path('experiments/room_background_replay_fixture_1');records=json.loads((root/'observations.json').read_text())['records'];plans=json.loads((root/'selected-plans.json').read_text())
    envs=[SimpleNamespace(frame=None,sensor_age=0.,estimated_pos=np.zeros(3),prediction_acceleration=3.,proposed_control_plan=None) for _ in range(2)];guards=[RobustProvisionalShield(envs[0]),BackgroundShield(envs[1])];bad=[[],[]]
    for r,plan in zip(records,plans):
        for i,(e,g) in enumerate(zip(envs,guards)):
            e.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in r['frame'].items()});e.estimated_pos=np.array(r['estimated_position']);e.sensor_age=r['sensor_age'];e.proposed_control_plan=np.array(plan)
            g.filter(r['requested'],r['velocity'])
            if not g.certified:bad[i].append(r['step'])
        if all(g.forecast is not None for g in guards):assert np.array_equal(guards[0].forecast.points,guards[1].forecast.points)
    assert bad[0]==[12] and bad[1]==[]
    assert guards[1].background_suppressed
