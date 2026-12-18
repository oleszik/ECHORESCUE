import numpy as np
from echorescue_nav.room_clearance_navigation import ClearancePlanner


def test_weighted_route_retains_endpoint_and_avoids_blocked_cells():
    p=ClearancePlanner();grid=p.boundary.copy();grid[18:22,5:27,:]=True
    p.seen[:]=True
    start=np.array([2.,3.,2.]);goal=np.array([8.,3.,2.])
    p.plan(start,goal,grid)
    assert p.path
    np.testing.assert_array_equal(p.path[-1],goal)
    assert all(not grid[tuple(p.cell(x))] for x in p.path)
    assert max(x[1] for x in p.path)>6.75


def test_impossible_arrival_stays_unreachable_and_map_is_unmodified():
    p=ClearancePlanner();grid=np.ones(tuple(p.shape),bool);grid[4:8,4:8,4:8]=False
    before=grid.copy();p.plan([1.5,1.5,1.5],[8.,8.,2.],grid)
    assert not p.path
    np.testing.assert_array_equal(grid,before)


def test_executive_preserves_all_parent_logic_except_agent_import():
    from pathlib import Path
    parent=Path('echorescue_nav/room_interval_mapped.py').read_text()
    candidate=Path('echorescue_nav/room_clearance_executive.py').read_text()
    assert candidate==parent.replace('from .room_interval_navigation import MapPauseAgent as RefugeAgent','from .room_clearance_navigation import ClearanceAgent as RefugeAgent')
