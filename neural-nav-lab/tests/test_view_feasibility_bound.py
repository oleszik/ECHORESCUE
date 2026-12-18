import numpy as np
from scripts.analyze_view_feasibility import bound

def record():return dict(position=[5.,5.,2.],velocity=[0.,0.,0.],cap=.5,now=0.,tracks=[],unknown_speed=.8)

def test_optimistic_bound_does_not_invent_infeasibility_in_empty_space():
    r=record();coarse=bound(r);fine=bound(r,spacing=.005)
    assert coarse['upper_bound_m']>=2. and fine['upper_bound_m']>=2.
    assert fine['upper_bound_m']<coarse['upper_bound_m']

def test_cover_radius_accounts_for_values_between_grid_centres():
    r=record();r['tracks']=[dict(centre=[5.,5.,2.],half=[100.,100.,1.],stamp=0.)]
    b=bound(r)
    assert b['upper_bound_m']<0.
    assert abs(b['upper_bound_m']-b['sampled_maximum_m']-b['cell_cover_radius_m'])<1e-8

def test_reachable_cover_includes_large_measured_initial_velocity():
    r=record();r['velocity']=[2.,0.,0.];b=bound(r)
    np.testing.assert_allclose(b['reachable_lo'],[.2,3.2])
    np.testing.assert_allclose(b['reachable_hi'],[9.8,6.8])

def test_zero_reachable_extent_still_checks_the_stationary_point():
    r=record();r['cap']=0.;b=bound(r)
    assert b['cells']==1 and b['upper_bound_m']>=2.
