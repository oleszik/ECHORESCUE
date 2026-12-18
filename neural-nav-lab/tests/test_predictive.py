import numpy as np
from echorescue_nav.search import DenseSafetyEnv,PredictiveShield
from gymnasium.utils.env_checker import check_env


def test_dense_contract_and_seed():
    check_env(DenseSafetyEnv(),skip_render_check=True)
    a,b=DenseSafetyEnv(),DenseSafetyEnv()
    oa,_=a.reset(seed=102);ob,_=b.reset(seed=102)
    np.testing.assert_array_equal(oa,ob)
    np.testing.assert_array_equal(a.dense_ranges,b.dense_ranges)
    assert len(a.dense_ranges)==226


def test_predictive_avoids_observed_obstacle():
    class Sensed:
        dense_rays=np.array([[1.,0,0]])
        dense_ranges=np.array([.6])
    cmd,overridden=PredictiveShield(Sensed()).filter([1,0,0],[0,0,0],[],[])
    assert overridden
    assert np.linalg.norm(cmd-np.array([1.,0,0]))>.1


def test_invalid_command_and_clear_space():
    env=DenseSafetyEnv();env.reset(seed=1)
    command,changed=env.shield.filter([np.nan,0,0],np.zeros(3),[],[])
    assert changed and np.all(command==0)
    env.dense_ranges[:]=10
    command,changed=env.shield.filter([.2,0,0],np.zeros(3),[],[])
    np.testing.assert_allclose(command,[.2,0,0]);assert not changed


def test_repeated_commands_do_not_cross_observed_wall():
    from echorescue_nav.geometry import room_boxes
    env=DenseSafetyEnv(difficulty=0)
    env.reset(seed=3)
    env.pos=np.array([1.,5.,2.]);env.goal=np.array([8.,5.,2.])
    env.boxes=np.concatenate((room_boxes(env.size),np.array([[[2.,0.,0.],[2.2,10.,4.]]])))
    env._observe()
    for _ in range(50):
        _,_,term,trunc,info=env.step(np.array([1.,0.,0.]))
        assert not info['collision']
        if term or trunc:break
