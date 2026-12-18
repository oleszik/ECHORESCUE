"""Actual nearby-object association failure, with only measured track inputs."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.room_coherent_safety import RoomCoherentShield
from echorescue_nav.room_associated_safety import AssociatedShield
from echorescue_nav.room_associated_navigation import AssociatedAgent

def tracker(centre,half):return Track(np.array(centre,float),np.array(half,float),np.zeros(3),0.,1)

def prepare(guard):
 guard.cloud_hazards.append((0.,np.array([[5.65,y,z] for y in [6.,6.15] for z in [1.,2.]])))
 guard.tracker.tracks=[tracker([4.966,6.171,1.7],[.22,.22,.93]),tracker([5.92,6.08,1.62],[.28,.2,.93])]

def test_occupant_evidence_does_not_make_adjacent_clutter_move():
 old=RoomCoherentShield(SimpleNamespace());new=AssociatedShield(SimpleNamespace());prepare(old);prepare(new)
 frame=SimpleNamespace(stamp=0.);position=np.array([3.67,7.14,2.12])
 before=old._risk_tracks(frame,0.,position);after=new._risk_tracks(frame,0.,position)
 assert len(before)==2 and len(after)==1 and after[0].centre[0]>5.5
 assert after[0].uncertain and new.unknown_speed_bound==.8
 assert len(new.cloud_hazards)==1 and len(new.cloud_hazards[0][1])==4

def test_measured_near_edge_points_keep_unknown_body_guarded():
 guard=AssociatedShield(SimpleNamespace());guard.cloud_hazards.append((0.,np.array([[5.7,y,z] for y in [5.,5.1] for z in [1.,2.]])))
 guard.tracker.tracks=[tracker([6.,5.,1.5],[.2,.2,1.])]
 risks=guard._risk_tracks(SimpleNamespace(stamp=0.),0.,np.array([4.,5.,2.]))
 assert len(risks)==1 and risks[0].uncertain and np.all(risks[0].half[:2]>=.5)

def test_unassociated_raw_returns_remain_available_to_forecast():
 guard=AssociatedShield(SimpleNamespace());guard.cloud_hazards.append((0.,np.array([[6.,5.,2.]])))
 assert guard._risk_tracks(SimpleNamespace(stamp=0.),0.,np.array([5.,5.,2.]))==[]
 assert len(guard.cloud_hazards)==1

def test_planner_and_actual_guard_are_independent_associated_instances():
 agent=AssociatedAgent(None);actual=AssociatedShield(SimpleNamespace())
 assert type(agent.advisory) is type(actual) and agent.advisory.tracker is not actual.tracker

import pytest
from echorescue_nav.robust_sensing import ScanFrame

def vertical_environment(top=True,close=False):
 z=3.8 if close and top else (3.338 if top else .662);sign=1. if top else -1.;position=np.array([5.,5.,z]);distance=4.-z if top else z
 return SimpleNamespace(frame=ScanFrame(0.,position.copy(),np.tile([0.,0.,sign],(8,1)),np.full(8,distance),np.zeros(3)),estimated_pos=position,sensor_age=0.,prediction_acceleration=3.)

@pytest.mark.parametrize('top',[True,False])
@pytest.mark.parametrize('acceleration',[2.,3.])
def test_vertical_escape_is_certified_before_floor_or_ceiling_margin_is_lost(top,acceleration):
 env=vertical_environment(top);env.prediction_acceleration=acceleration;old=RoomCoherentShield(env);new=AssociatedShield(env);velocity=np.array([0.,0.,.3 if top else -.3])
 before,_=old.filter(np.zeros(3),velocity);after,_=new.filter(np.zeros(3),velocity)
 assert not old.certified and new.certified and new.last_clearance>=.65
 assert after[2]<-.4 if top else after[2]>.4
 assert np.linalg.norm(after)<=.5+1e-12

def test_late_ceiling_escape_improves_clearance_without_false_certificate():
 env=vertical_environment(True,True);old=RoomCoherentShield(env);new=AssociatedShield(env);velocity=np.array([0.,0.,.01])
 old.filter(np.zeros(3),velocity);command,_=new.filter(np.zeros(3),velocity)
 assert np.linalg.norm(old.last_command)<.02 and command[2]<-.4
 assert new.last_clearance>old.last_clearance+.005 and not new.certified

def test_vertical_motion_does_not_bypass_a_measured_occupant_column():
 from test_room_coherent_regression import sensed,tracked
 env=sensed();guard=AssociatedShield(env);guard.tracker.last_stamp=0.
 guard.tracker.tracks=[tracked(np.array([5.4,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0.,0.]),0.,8)]
 guard.filter([0.,0.,.5],np.zeros(3));assert not guard.certified
