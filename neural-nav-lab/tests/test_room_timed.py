"""Timed plan validation, independent backups and constant-command comparison."""
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_timed_safety import TimedShield
from echorescue_nav.room_timed_forecast import TimedForecast
from echorescue_nav.room_motion_forecast import MotionForecast

def sensed(distance=1.,stamp=0.):
 p=np.array([5.,5.,2.]);return SimpleNamespace(frame=ScanFrame(stamp,p.copy(),np.tile([1.,0.,0.],(8,1)),np.full(8,distance),np.zeros(3)),estimated_pos=p,sensor_age=0.,prediction_acceleration=3.,proposed_control_plan=None)

def test_short_command_with_stop_backup_can_pass_when_constant_command_cannot():
 e=sensed();g=TimedShield(e);g.observe(np.zeros(3));command=np.array([.5,0,0]);constant=g.forecast.rollout(command,np.zeros(3))[0][0]
 safe,_=g.select(command,np.zeros(3))
 assert constant<.65 and g.certified and g.last_clearance>=.65 and np.allclose(safe,command)
 assert np.max(np.abs(g.selected_plan[-6:]))==0 and g.terminal_speed<=.15

def test_untrusted_plan_is_recomputed_and_rejected_when_it_hits_a_wall():
 e=sensed();e.proposed_control_plan=np.tile([.5,0,0],(18,1));g=TimedShield(e);g.filter([.5,0,0],np.zeros(3))
 assert g.plan_kind!='submitted' and g.certified
 assert not np.array_equal(g.selected_plan,e.proposed_control_plan)

@pytest.mark.parametrize('bad',[{'not':'controls'},[[0,0]],np.full((18,3),np.nan),np.tile([.6,0,0],(18,1))])
def test_malformed_or_overspeed_proposals_cannot_bypass_guard(bad):
 e=sensed(3.);e.proposed_control_plan=bad;g=TimedShield(e);command,_=g.filter(np.zeros(3),np.zeros(3))
 assert g.plan_kind!='submitted' and np.linalg.norm(command)<=.5+1e-10

def test_guard_does_not_trust_a_plan_with_a_different_first_command():
 e=sensed(3.);e.proposed_control_plan=np.zeros((18,3));e.proposed_control_plan[0]=[0,.25,0];g=TimedShield(e);g.filter([.25,0,0],np.zeros(3))
 assert g.plan_kind!='submitted'

def test_certified_tail_is_retained_and_revalidated_when_new_proposal_is_invalid():
 e=sensed(3.);plan=np.zeros((18,3));plan[:12]=[.25,0,0];e.proposed_control_plan=plan;g=TimedShield(e);g.filter(plan[0],np.zeros(3));assert g.certified and g.plan_kind=='submitted'
 e.proposed_control_plan=np.full((18,3),np.nan);e.frame.stamp=.1
 g.filter(plan[1],np.zeros(3));assert g.certified and g.plan_kind=='stored_backup'
 assert np.allclose(g.last_command,plan[1])

def test_missing_sensor_data_revokes_backup_instead_of_blind_motion():
 e=sensed(3.);g=TimedShield(e);g.filter([.25,0,0],np.zeros(3));assert g.backup is not None
 e.sensor_age=.36;command,_=g.filter([.5,0,0],np.zeros(3))
 assert np.linalg.norm(command)==0 and g.backup is None and not g.certified and np.isnan(g.last_clearance)

def test_actual_dynamic_loss_is_included_in_certificate():
 q=SimpleNamespace(centre=np.array([6.2,5.,2.]),half=np.array([.3,.3,1.]),velocity=np.array([0.,.65,0.]),stamp=0.,uncertain=False,retained=False)
 f=MotionForecast([5.,5.,2.],0.,np.empty((0,3)),[q],[]);engine=TimedForecast(f);plan=np.zeros((18,3));result=engine.evaluate(plan,np.zeros(3))
 assert result.loss_minimum[0]<result.normal_minimum[0] and not engine.valid(result,plan)[0]

def test_sequence_dynamics_match_constant_rollout_for_identical_setpoints():
 f=MotionForecast([5.,5.,2.],0.,np.array([[2.,0,0]]),[],[]);command=np.array([.2,.1,0]);velocity=np.array([.1,0,0]);engine=TimedForecast(f)
 result=engine.evaluate(np.tile(command,(18,1)),velocity);original=f.rollout(command,velocity)
 assert result.normal_minimum[0]==pytest.approx(original[0][0],abs=1e-12)
 assert np.allclose(result.positions[0,-1],original[2][0])
 assert not engine.valid(result,np.tile(command,(18,1)))[0] # no terminal braking

def test_ceiling_escape_has_vertical_authority_and_no_false_margin_claim():
 e=sensed();e.estimated_pos=np.array([5.,5.,3.8]);e.frame=ScanFrame(0.,e.estimated_pos.copy(),np.tile([0.,0.,1.],(8,1)),np.full(8,.2),np.zeros(3));g=TimedShield(e)
 command,_=g.filter(np.zeros(3),np.array([0.,0.,.01]))
 assert command[2]<-.4 and not g.certified
