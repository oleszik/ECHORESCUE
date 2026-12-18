import json
import shutil
from pathlib import Path
import numpy as np
import pytest
from echorescue_nav.selected import load_selected
from echorescue_nav.selected_search import DenseSafetyEnv


def test_selected_model_loads_and_meets_saved_gate():
    model,card=load_selected()
    assert card['safety_clearance_m']==.6
    assert all(row['success_rate']>=.9 and row['collision_rate']<=.02 for row in card['results'])
    env=DenseSafetyEnv(sensors='lidar',difficulty=2,clearance=card['safety_clearance_m'])
    obs,_=env.reset(seed=90000)
    action,_=model.predict(obs,deterministic=True)
    assert action.shape==(3,) and np.all(np.isfinite(action))
    obs,_,_,_,_=env.step(action)
    assert env.observation_space.contains(obs)


def test_selected_model_rejects_tampering(tmp_path):
    import echorescue_nav.selected as selected
    root=Path(selected.__file__).resolve().parents[1]/'models/selected_cpu_ppo'
    shutil.copy2(root/'model.json',tmp_path/'model.json')
    (tmp_path/'model.zip').write_bytes(b'invalid')
    with pytest.raises(ValueError,match='checksum'):
        load_selected(tmp_path)
