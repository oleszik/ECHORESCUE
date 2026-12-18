import numpy as np
from echorescue_nav.room_recovery import Coverage,TrustedPlanner,ProgressWatch,breadcrumb_return,observed_line_free,trusted_ranges

def test_maximum_range_and_invalid_samples_never_certify_free_space():
 c=Coverage([[[0,0],[4,4]]]);rays=np.array([[np.cos(a),np.sin(a),0.] for a in np.arange(16)*np.pi/8]);ranges=np.full(16,10.)
 for t in range(100):c.update(t,[1.5,1.5,2.],rays,ranges)
 assert not c.snapshot()['coverage_cells']
 assert np.array_equal(trusted_ranges([10.,np.inf,np.nan,0.,2.]),[0,0,0,0,2])

def test_confirmed_finite_returns_only_credit_cells_before_the_hit():
 c=Coverage([[[0,0],[4,4]]])
 for t in [1,2,3]:c.update(t,[.4,.4,2.],[[1.,0.,0.]],[1.5])
 points=np.array(c.snapshot()['coverage_cells']);assert len(points)>0 and points[:,0].max()<1.65

def test_arrival_region_recovery_preserves_map_and_clearance():
 p=TrustedPlanner();position=np.array([2.,2.,2.]);goal=np.array([4.,2.,2.]);grid=p.boundary.copy();grid[tuple(p.cell(goal))]=True;before=grid.copy()
 p.plan(position,goal,grid)
 assert p.path and np.linalg.norm(p.path[-1]-goal)<=.4
 assert not grid[tuple(p.cell(p.path[-1]))] and np.array_equal(grid,before)

def test_progress_watch_distinguishes_moving_detour_and_stall():
 w=ProgressWatch()
 assert not any(w.stalled(i,[2+i*.01,2.,2.],[8,2,2]) for i in range(100))
 w=ProgressWatch();assert any(w.stalled(i,[2.,2.,2.],[8,2,2]) for i in range(100))

def test_breadcrumbs_end_at_unchanged_home_and_shortcuts_require_observation():
 home=np.array([1.,1.,2.]);trail=[home+i*np.array([.1,0,0]) for i in range(30)];back=breadcrumb_return(trail,home)
 assert np.array_equal(back[-1],home)
 assert all(a[0]>=b[0] for a,b in zip(back,back[1:]))
 p=TrustedPlanner();grid=p.boundary.copy();start=np.array([2.,2.,2.]);end=np.array([3.,2.,2.])
 assert not observed_line_free(p,start,end,grid)
 p.seen[:]=True;assert observed_line_free(p,start,end,grid)


def test_reference_scan_pose_is_time_registered_and_outside_history_rejected():
 from types import SimpleNamespace
 from echorescue_nav.room_recovery import scan_truth_position
 history=[(0.,np.array([1.,2.,3.])),(1.,np.array([3.,2.,3.]))]
 assert np.allclose(scan_truth_position(SimpleNamespace(),history,.5),[2.,2.,3.])
 assert scan_truth_position(SimpleNamespace(),history,2.) is None
