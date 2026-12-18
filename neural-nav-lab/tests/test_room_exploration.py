import numpy as np
from echorescue_nav.room_exploration import Coverage,RoomExecutive
from echorescue_nav.search_return import MissionPlan
from echorescue_nav.room_world import layout
from echorescue_nav.geometry import swept_collision

def test_layout_blocks_direct_route_and_preserves_open_doors():
 for seed in range(10):
  d=layout(seed);boxes=np.array(d['boxes'])
  assert swept_collision(np.array(d['start']),np.array(d['goal']),boxes,.22)
  for x,y in zip([3.1,6.6],d['task']['doors']):
   assert not swept_collision(np.array([x-1,y,2]),np.array([x+1,y,2]),boxes,.5)

def test_coverage_needs_three_distinct_fresh_frames_and_stops_before_hit():
 c=Coverage([[[0,0],[4,4]]]);p=np.array([.4,.4,2.]);r=np.array([[1.,0,0]])
 for _ in range(5):c.update(1.,p,r,[2.])
 assert not c.snapshot()['coverage_cells']
 c.update(2.,p,r,[2.],age=1.);assert c.last_stamp==1.
 for t in [2.,3.]:c.update(t,p,r,[2.])
 cells=np.array(c.snapshot()['coverage_cells']);assert len(cells)>0 and cells[:,0].max()<2.15
 assert c.visited=={0}

def test_unentered_room_is_not_completed_even_if_visible():
 c=Coverage([[[0,0],[2,2]],[[3,0],[5,2]]]);c.counts[:]=3;c.visited.add(0)
 e=RoomExecutive(MissionPlan(search_steps=2),[dict(room=1),dict(room=1)],c)
 e.update(1,True,None,.1);e.update(3,False,None,.3)
 assert not e.room_results and e.area_index==1 and e.phase=='outbound'
 e.update(4,True,None,.4);e.update(6,False,None,.6)
 assert e.aborted and e.phase=='return' and not e.room_results

def test_completed_room_advances_to_adjacent_room_and_partial_counts_reset():
 c=Coverage([[[0,0],[2,2]],[[3,0],[5,2]]]);c.counts[:]=3;c.visited.add(0)
 goals=[dict(room=0),dict(room=0),dict(room=1)]
 e=RoomExecutive(MissionPlan(search_steps=2),goals,c);e.update(1,True,None,.1);e.update(3,False,None,.3)
 assert len(e.room_results)==1 and e.area_index==2 and not e.observations

def test_sensor_coverage_never_uses_floorplan_truth_for_visibility():
 c=Coverage([[[0,0],[4,4]]]);p=np.array([.4,.4,2.]);r=np.array([[1.,0,0]])
 for t in [1.,2.,3.]:c.update(t,p,r,[.5])
 assert len(c.snapshot()['coverage_cells'])<=1


def test_portal_transit_does_not_count_as_a_room_search():
 c=Coverage([[[0,0],[3,10]],[[3.4,0],[6.6,10]]])
 e=RoomExecutive(MissionPlan(),[dict(room=1,transit=True),dict(room=1)],c)
 e.update(7,True,None,.7)
 assert e.area_index==1 and e.phase=='outbound' and not e.area_results and not e.room_results

def test_invalid_ray_cannot_create_coverage():
 c=Coverage([[[0,0],[4,4]]]);p=np.array([.4,.4,2.])
 for t in [1.,2.,3.]:c.update(t,p,[[0.,0.,0.]],[10.])
 assert not c.snapshot()['coverage_cells']


def test_cpu_first_scan_belongs_to_new_room_scene_not_parent_reset():
 from echorescue_nav.room_world import make_env
 for seed in [28010000000,28010000001]:
  env=make_env();env.reset(seed=seed)
  assert np.linalg.norm(env.frame.position-env.estimated_pos)<1e-6
  assert env.frame.stamp==0.
  assert np.linalg.norm(env.pos-np.array(layout(seed)['start']))<1e-6
