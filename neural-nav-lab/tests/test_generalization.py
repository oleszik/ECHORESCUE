import numpy as np
from echorescue_nav.generalization import FAMILIES,make_scene,GeneralizationEnv
from echorescue_nav.geometry import swept_collision

def test_new_layouts_are_blocked_and_have_valid_witnesses():
    for family in FAMILIES:
        for seed in range(30):
            s=make_scene(family,seed)
            assert swept_collision(s.start,s.goal,s.boxes)
            assert all(not swept_collision(a,b,s.boxes,.5) for a,b in zip(s.witness,s.witness[1:]))
            assert np.array_equal(s.boxes,make_scene(family,seed).boxes)

def test_training_observation_and_fault_seed_are_reproducible():
    a=GeneralizationEnv(planned=True);b=GeneralizationEnv(planned=True)
    x,_=a.reset(seed=123);y,_=b.reset(seed=123)
    assert x.shape==(129,) and np.isfinite(x).all()
    assert np.array_equal(x,y) and np.array_equal(a.dense_ranges,b.dense_ranges)
    for _ in range(3):
        x,*_=a.step(np.zeros(3));y,*_=b.step(np.zeros(3));assert np.array_equal(x,y)
