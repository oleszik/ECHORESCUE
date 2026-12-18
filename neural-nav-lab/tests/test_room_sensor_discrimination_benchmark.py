import numpy as np
import pytest
from echorescue_nav.room_sensor_discrimination_benchmark import residual_alarm,sample_geometry,scene_geometry
from echorescue_nav.room_probe_sensor import BASE_RAYS


def test_signed_gate_uses_both_limits_and_ignores_invalid_returns():
    assert not residual_alarm(np.array([-.06,.10,-3.]),np.array([True,True,False]))
    assert residual_alarm(np.array([-.06001]),np.array([True]))
    assert residual_alarm(np.array([.10001]),np.array([True]))
    assert not residual_alarm(np.array([]),np.array([],bool))


def test_clean_static_source_is_exact_map_geometry():
    for profile in ['baseline','responsive15','dense117']:
        for g in sample_geometry(profile,'lateral','static_edge'):
            assert not g['actor_hit'].any()
            assert not residual_alarm(np.zeros(g['roi'].sum()),np.ones(g['roi'].sum(),bool))
            np.testing.assert_array_equal(g['rays'][:len(BASE_RAYS)],BASE_RAYS)


def test_occluded_actor_is_physically_present_but_not_visible():
    for profile in ['baseline','responsive15','dense117']:
        assert all(not g['actor_hit'].any() for g in sample_geometry(profile,'stationary','occluded_thin'))
    static,actor=scene_geometry('occluded_thin',.3)
    assert actor is not None
    assert not np.any(np.all((actor[1]>static[:,0])&(actor[0]<static[:,1]),axis=1))


def test_crossing_actor_generates_real_foreground_returns():
    rows=sample_geometry('dense117','stationary','thin_crossing')
    assert any(g['actor_hit'].any() for g in rows)
    assert max(len(g['rays']) for g in rows)==1783
    assert all(np.linalg.norm(rows[i+1]['origin']-rows[i]['origin'])==0 for i in range(len(rows)-1))
    lateral=sample_geometry('dense117','lateral','thin_crossing')
    assert np.linalg.norm(lateral[-1]['origin']-lateral[0]['origin'])==pytest.approx(.14)
