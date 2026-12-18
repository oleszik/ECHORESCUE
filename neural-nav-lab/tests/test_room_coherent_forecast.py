"""Shared forecast parity, conservative maps and independent safety authority."""
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_coherent_safety import RoomCoherentShield
from echorescue_nav.room_surface_safety import RoomUncertainShield
from echorescue_nav.room_coherent_navigation import CoherentAgent,CoherentPlanner
from test_room_surface_tracking import scans

def risk(uncertain=True):return SimpleNamespace(centre=np.array([7.4,5.,2.]),half=np.array([.5,.5,1.]),velocity=np.zeros(3),stamp=0.,uncertain=uncertain,retained=False)
def forecast(q=None,hazards=()):return MotionForecast([5.,5.,2.],.2,np.empty((0,3)),[] if q is None else [q],hazards)

def test_uncertain_extent_and_measurement_age_match_guard_contract():
 f=forecast(risk());assert f.motion_clearance([5.,5.,2.],1.)[0]==pytest.approx(2.4-.5-.8*1.2)
 q=risk(False);assert forecast(q).motion_clearance([5.,5.,2.],1.)[0]==pytest.approx(2.4-.5-.12*1.2)

def test_raw_returns_expand_without_confirmed_tracks():
 f=forecast(hazards=[(0.,np.array([[7.4,5.,2.]]))]);assert f.motion_clearance([5.,5.,2.],1.)[0]==pytest.approx(2.4-.8*1.2)

def test_planar_projection_never_overstates_3d_clearance():
 f=forecast(hazards=[(0.,np.array([[7.4,5.,1.]]))]);points=np.array([[5.,5.,2.],[6.,5.,3.]])
 assert np.all(f.motion_clearance(points,.8,True)<=f.motion_clearance(points,.8))

def test_snapshots_do_not_share_mutable_tracks_or_geometry():
 q=risk();f=forecast(q);q.centre[:]=0
 assert f.tracks[0].centre[0]==7.4
 with pytest.raises(ValueError):f.tracks[0].half[0]=0.
 with pytest.raises(ValueError):f.position[0]=0.

def test_unknown_envelope_blocks_route_even_without_confirmed_motion():
 planner=CoherentPlanner();planner.forecast=forecast(risk());grid=planner.blocked(np.array([2.,5.,2.]))
 assert grid[tuple(planner.cell([5.9,5.,2.]))]
 # Base static-memory arrays and seen evidence are not invented/erased.
 assert not planner.occupied.any() and not planner.seen.any()

def test_boundary_and_prior_survive_current_cell_escape_exception():
 p=CoherentPlanner(rooms=[[[0,0],[3.1,10]],[[3.4,0],[10,10]]],doors=[3.]);p.forecast=forecast(risk())
 point=np.array([3.2,7.,2.]);assert p.blocked(point)[tuple(p.cell(point))]

@pytest.mark.parametrize('moving',[False,True])
@pytest.mark.parametrize('seed',[10,11])
def test_forecast_refactor_preserves_frozen_guard_bounds(moving,seed):
 env=SimpleNamespace(frame=None,sensor_age=0.,estimated_pos=np.zeros(3),prediction_acceleration=2.)
 old=RoomUncertainShield(env);new=RoomCoherentShield(env)
 for i,(frame,pos,age) in enumerate(scans(moving,seed)):
  env.frame=frame;env.estimated_pos=pos;env.sensor_age=age;velocity=np.array([.02,0.,0.]);command=np.array([.2*np.sin(i),.1,0.])
  old.filter(command,velocity);new.observe(velocity)
  if new.forecast is not None:
   bound=new.forecast.rollout(old.last_command,velocity)[0][0]
   assert bound==pytest.approx(old.last_clearance,abs=1e-10)
   zero_bound=new.forecast.rollout(np.zeros(3),velocity)[0][0]
   assert new.forecast.hold_clearance(velocity,zero_bound)==pytest.approx(old.hold_clearance,abs=1e-10)
  assert (old.confirmed_count,old.uncertain_count,len(old.cloud_hazards))==(new.confirmed_count,new.uncertain_count,len(new.cloud_hazards))
  new.select(command,velocity)

def test_planner_cannot_mutate_independent_actual_guard():
 a=CoherentAgent(None);actual=RoomCoherentShield(SimpleNamespace())
 assert a.advisory is not actual and a.advisory.tracker is not actual.tracker
 a.advisory.risk_memory.append(risk());assert not actual.risk_memory

def test_missing_data_cannot_leave_an_old_forecast_available():
 a=CoherentAgent(None);a.advisory.forecast=forecast(risk())
 action=a.act(np.zeros(129),np.array([5.,5.,2.]),np.array([8.,5.,2.]),None,np.inf)
 assert np.linalg.norm(action)==0 and a.advisory.forecast is None and not a.waiting_certified

def test_staging_cannot_invent_observed_free_cells():
 a=CoherentAgent(None);a.advisory.forecast=forecast(risk());a.route_forecast=a.advisory.forecast;a.planner.forecast=a.route_forecast;p=np.array([2.,5.,2.]);grid=a.planner.blocked(p)
 from scipy.ndimage import label
 components,_=label(~grid);component=components[tuple(a.planner.cell(p))]
 assert a.staging_point(p,np.array([8.,5.,2.]),grid,components,component) is None

def test_staging_stays_in_reachable_observed_cells_outside_uncertainty():
 a=CoherentAgent(None);a.advisory.forecast=forecast(risk());a.route_forecast=a.advisory.forecast;a.planner.forecast=a.route_forecast;a.planner.seen[:]=True;p=np.array([2.,5.,2.]);grid=a.planner.blocked(p)
 from scipy.ndimage import label
 components,_=label(~grid);component=components[tuple(a.planner.cell(p))]
 point=a.staging_point(p,np.array([8.,5.,2.]),grid,components,component)
 assert point is not None and not grid[tuple(a.planner.cell(point))]
 assert components[tuple(a.planner.cell(point))]==component
 assert a.advisory.forecast.motion_clearance(point,2.4,True)[0]>=1.18

def test_reachable_arrival_region_is_not_treated_as_traffic_wait():
 p=CoherentPlanner();grid=np.ones(tuple(p.shape),bool);start=np.array([2.,5.,2.]);goal=np.array([4.1,5.,2.]);cell=p.cell(goal)
 # The nominal goal cell is occupied, but a connected cell inside the existing
 # 0.4m arrival region is free. No task threshold is widened.
 alt=cell-np.array([1,0,0]);grid[tuple(alt)]=False;components=np.zeros(tuple(p.shape),int);components[tuple(alt)]=1
 target=p.arrival_target(start,goal,grid,components,1)
 assert target is not None and np.linalg.norm(target-goal)<=.4 and not grid[tuple(p.cell(target))]

def test_arrival_region_cannot_jump_disconnected_components():
 p=CoherentPlanner();grid=np.zeros(tuple(p.shape),bool);components=np.ones(tuple(p.shape),int);goal=np.array([8.,5.,2.]);c=p.cell(goal)
 components[c[0]-3:c[0]+4,c[1]-3:c[1]+4,c[2]-3:c[2]+4]=2
 assert p.arrival_target(np.array([2.,5.,2.]),goal,grid,components,1) is None


def test_detection_loss_reserve_cannot_weaken_the_guard_forecast():
 q=risk(False);q.velocity=np.array([.3,0.,0.]);f=forecast(q);reserve=f.after_detection_loss()
 assert reserve.tracks[0].uncertain and reserve.tracks[0].retained
 assert reserve.tracks[0].stamp==pytest.approx(-.1)
 assert np.linalg.norm(reserve.tracks[0].velocity)==0
 points=np.array([[5.,5.,2.],[7.4,6.,2.]])
 # The measured state is not mutated and keeps the original guard contract.
 assert not f.tracks[0].uncertain and f.tracks[0].stamp==0
 assert reserve.motion_clearance(points,.8)[0]<=f.motion_clearance(points,.8)[0]

def test_static_bottleneck_is_not_an_approaching_occupant():
 from test_room_coherent_regression import sensed,tracked
 e=sensed(.8);guard=RoomCoherentShield(e);guard.tracker.last_stamp=0.
 guard.tracker.tracks=[tracked(np.array([8.5,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0.,0.]),0.,8)]
 command,_=guard.filter(np.zeros(3),np.zeros(3))
 assert guard.hold_clearance<1.05 and guard.motion_hold_clearance>1.05
 assert guard.certified and np.linalg.norm(command)<1e-8 and guard.anticipatory_retreats==0
