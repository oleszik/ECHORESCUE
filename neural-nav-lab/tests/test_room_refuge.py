"""Independent route, state-machine and plant-target regressions."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_refuge_navigation import RefugePlanner,TrafficCoordinator,separation
from echorescue_nav.room_refuge_safety import confirmed_motion
from echorescue_nav.dynamic_sensing import Track

def tracker(centre=(7.2,5.,2.),velocity=(-.4,0.,0.)):
 v=np.array(velocity);q=Track(np.array(centre),np.array([.3,.3,1.]),v,0.,10)
 q.history=[(-dt,q.centre-v*dt) for dt in np.arange(9,-1,-1)*.1];assert confirmed_motion(q);return q

def planner():
 p=RefugePlanner();p.seen[:]=True;p.tracker.tracks=[tracker()];return p

def test_planner_cell_centres_respect_independent_guard_hard_volume():
 p=RefugePlanner();points=p.point(np.argwhere(~p.boundary))
 assert np.all(points>=.65) and np.all(points<=p.size-.65)
 assert np.all(points[:,2]<=3.25)

def test_refuge_is_observed_free_and_outside_predicted_corridor():
 p=planner();c=TrafficCoordinator();start=np.array([5.,5.,2.]);point=c.select_refuge(start,np.array([8.,5.,2.]),p,p.tracker.tracks,0.)
 assert point is not None
 assert separation(point,p.tracker.tracks,0.)[0]>=1.05
 assert p.line_free(start,point,p.blocked(start))

def test_unknown_cells_cannot_be_used_as_refuge():
 p=planner();p.seen[:]=False;c=TrafficCoordinator();start=np.array([5.,5.,2.])
 assert c.select_refuge(start,np.array([8.,5.,2.]),p,p.tracker.tracks,0.) is None

def test_conflict_selects_refuge_without_changing_mission_goal():
 p=planner();c=TrafficCoordinator();start=np.array([5.,5.,2.]);goal=np.array([8.,5.,2.]);before=goal.copy()
 target=c.target(start,goal,np.array([6.4,5.,2.]),p,SimpleNamespace(stamp=0.),0.)
 assert c.mode=='refuge' and np.linalg.norm(target-goal)>.5 and np.array_equal(goal,before)
 assert c.events and c.selections==1

def test_clearance_requires_three_distinct_fresh_frames_to_resume():
 p=planner();c=TrafficCoordinator();start=np.array([5.,5.,2.]);goal=np.array([8.,5.,2.]);frame=SimpleNamespace(stamp=0.)
 c.target(start,goal,np.array([6.4,5.,2.]),p,frame,0.);assert c.mode=='refuge'
 p.tracker.tracks=[]
 for stamp in [.1,.1,.2]:
  frame.stamp=stamp;c.target(start,goal,goal,p,frame,stamp);assert c.mode!='cruise'
 frame.stamp=.3;c.target(start,goal,goal,p,frame,.3);assert c.mode=='cruise' and c.resumes==1

def test_cpu_adapter_preserves_original_physics_when_control_target_is_goal():
 from echorescue_nav.room_traffic_world import make_env
 from echorescue_nav.room_refuge_control import install
 a=make_env();b=make_env();install(b,'cpu')
 try:
  a.reset(seed=31010000000);b.reset(seed=31010000000);b.navigation_target=b.goal.copy()
  for action in [np.array([.1,.2,0.])]*6:
   x=a.step(action);y=b.step(action)
   assert np.allclose(a.pos,b.pos) and np.allclose(a.velocity,b.velocity)
   assert x[2:4]==y[2:4] and x[4]['collision']==y[4]['collision']
 finally:a.close();b.close()

def test_near_goal_tracker_honours_refuge_without_crediting_mission_arrival():
 from echorescue_nav.room_traffic_world import make_env
 from echorescue_nav.room_refuge_control import install
 class Capture:
  brakes=escapes=unavoidable=0
  def filter(self,command,velocity,*args,**kwargs):self.command=np.asarray(command);return command,False
 e=make_env();install(e,'cpu')
 try:
  e.reset(seed=31010000000);original=e.pos+np.array([.8,0,0]);e.goal=original.copy();e.navigation_target=e.estimated_pos+np.array([0.,-.5,0.]);e.shield=Capture()
  _,_,_,_,info=e.step([1.,0.,0.])
  assert e.shield.command[1]<0 and abs(e.shield.command[0])<1e-8
  assert not info['success'] and np.array_equal(e.goal,original)
 finally:e.close()


def test_receding_traffic_can_be_followed_without_claiming_route_is_empty():
 p=planner();p.tracker.tracks=[tracker(velocity=(.4,0.,0.))];c=TrafficCoordinator();start=np.array([5.,5.,2.]);goal=np.array([8.,5.,2.])
 target=c.target(start,goal,np.array([6.4,5.,2.]),p,SimpleNamespace(stamp=0.),0.,np.zeros(3),np.array([.5,0.,0.]))
 assert c.mode=='following' and 0<c.command_cap<.5 and np.array_equal(target,goal)


def test_near_target_override_cannot_bypass_flow_speed_limit():
 from echorescue_nav.room_traffic_world import make_env
 from echorescue_nav.room_refuge_control import install
 class Capture:
  brakes=escapes=unavoidable=0
  def filter(self,command,velocity,*args,**kwargs):self.command=np.asarray(command);return command,False
 e=make_env();install(e,'cpu')
 try:
  e.reset(seed=31010000000);e.goal=e.estimated_pos+np.array([.8,0.,0.]);e.navigation_target=e.goal.copy();e.navigation_speed_cap=.12;e.shield=Capture()
  e.step([1.,0.,0.]);assert np.linalg.norm(e.shield.command)<=.12+1e-8
 finally:e.close()


def test_dynamic_partition_does_not_mutate_observed_map_or_unrelated_walls():
 p=planner();q=p.tracker.tracks[0];p.frame=SimpleNamespace(stamp=0.)
 point=q.centre-q.velocity*4.;c=tuple(p.cell(point));wall=tuple(p.cell([2.,8.,2.]))
 p.occupied[c]=True;p.occupied[wall]=True;p.moving_returns=__import__('collections').deque([(0.,point,q.half.copy())],maxlen=80);p.motion_stamp=0.
 before=p.occupied.copy();seen=p.seen.copy();grid=p.blocked(np.array([5.,5.,2.]))
 assert np.array_equal(p.occupied,before) and np.array_equal(p.seen,seen)
 assert grid[wall] and not grid[c]


def test_temporal_forecast_distinguishes_crossing_and_receding_motion():
 from echorescue_nav.room_refuge_navigation import forecast
 p=np.array([5.,5.,2.]);cmd=np.array([.2,0.,0.])
 approaching=tracker(velocity=(-.4,0.,0.));receding=tracker(velocity=(.4,0.,0.))
 assert forecast(p,np.zeros(3),cmd,[approaching],0.)<.65
 assert forecast(p,np.zeros(3),cmd,[receding],0.)>1.05


def test_compact_motion_cannot_erase_supplied_floor_plan_wall():
 rooms=[[[0.,0.],[3.,10.]],[[3.3,0.],[10.,10.]]];p=RefugePlanner(rooms,[3.]);p.seen[:]=True
 q=tracker(centre=(3.1,5.,2.));p.tracker.tracks=[q];p.frame=SimpleNamespace(stamp=0.);c=tuple(p.cell(q.centre))
 p.occupied[c]=True;p.structure[c]=True;p.moving_returns=__import__('collections').deque([(0.,q.centre,q.half.copy())],maxlen=80);p.motion_stamp=0.
 assert p.blocked(np.array([1.5,5.,2.]))[c]


def test_long_wall_fragment_cannot_be_confirmed_as_compact_moving_occupant():
 q=tracker();q.half[0]=.8;assert not confirmed_motion(q)


def test_supplied_floor_plan_blocks_phantom_wall_shortcuts_but_leaves_portals():
 rooms=[[[0.,0.],[3.,10.]],[[3.3,0.],[7.,10.]],[[7.3,0.],[10.,10.]]]
 p=RefugePlanner(rooms,[3.,7.]);p.seen[:]=True;grid=p.blocked(np.array([1.5,5.,2.]))
 assert grid[tuple(p.cell([3.1,5.,2.]))]
 assert not grid[tuple(p.cell([3.1,3.,2.]))]
 assert not grid[tuple(p.cell([7.1,7.,2.]))]
 # Free-space memory cannot erase the supplied wall constraint.
 p.occupied[:]=False;p.structure[:]=False
 assert p.blocked(np.array([1.5,5.,2.]))[tuple(p.cell([3.1,5.,2.]))]


def test_incomplete_floor_plan_is_rejected():
 import pytest
 with pytest.raises(ValueError):RefugePlanner([[[0,0],[3,10]],[[3.3,0],[10,10]]],[])
