import numpy as np
from types import SimpleNamespace
from echorescue_nav.evasive_safety import EvasiveShield
from echorescue_nav.evasive_audit import audit
from echorescue_nav.conflict_audit import audit as old_audit
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.dynamic_sensing import Track
from echorescue_nav.geometry import directions

def fixture():
    p=np.array([5.,5.,2.]);rays=directions(16,3);frame=ScanFrame(1.,p,rays,np.full(len(rays),10.),np.zeros(3));e=SimpleNamespace(frame=frame,sensor_age=.1,estimated_pos=p,echo_frame=None,echo_age=np.inf);s=EvasiveShield(e)
    q=Track(np.array([6.8,5.,2.]),np.array([.4,.5,1.6]),np.array([-.5,0.,0.]),1.,8);q.history=[(.4+i*.15,q.centre.copy()) for i in range(5)];s.return_tracker.tracks=[q];s.return_tracker.last_stamp=1.
    return e,s

def test_emergency_moves_on_fresh_measurement_while_normal_gate_reacquires():
    e,s=fixture();s.gate.waiting=True;s.gate.last_stamp=0.;cmd,_=s.filter(np.zeros(3),np.zeros(3))
    assert s.gate.mode=='reacquire' and np.linalg.norm(cmd)>.2 and np.linalg.norm(cmd)<=.5;assert s.emergency_mode=='lidar_emergency'
    row=dict(lidar_age=.1,control_frame_stamp=1.,control_frame_valid=True,echo_age=1.,echo_valid=False,mode=s.emergency_mode,safe_command=cmd.tolist())
    history=dict(row,lidar_age=1.,control_frame_stamp=0.,safe_command=[0.,0.,0.],mode='hold')
    assert audit([history,row])['passed'];assert not old_audit([history,row],True)['passed']

def test_emergency_rejects_two_stale_modalities():
    e,s=fixture();s.evasion=np.array([0.,1.,0.]);s.evasion_until=10.;e.sensor_age=.5;cmd,_=s.filter(np.ones(3),np.zeros(3));assert np.array_equal(cmd,np.zeros(3));assert s.emergency_mode=='hold'

def test_acoustic_emergency_retains_lateral_escape_with_lower_cap():
    e,s=fixture();s.evasion=np.array([0.,1.,0.]);s.evasion_until=2.;e.echo_frame=e.frame;e.echo_age=0.;e.sensor_age=.5;cmd,_=s.filter(np.zeros(3),np.zeros(3));assert 0<np.linalg.norm(cmd)<=.4;assert s.emergency_mode=='acoustic_emergency'

def test_auditor_rejects_stale_or_overspeed_emergency():
    row=dict(lidar_age=.1,control_frame_stamp=1.,control_frame_valid=True,echo_age=0.,echo_valid=True,mode='lidar_emergency',safe_command=[.5,0.,0.]);assert audit([row])['passed']
    assert not audit([dict(row,lidar_age=.4)])['passed'];assert not audit([dict(row,safe_command=[.51,0,0])])['passed']
    assert not audit([dict(row,mode='acoustic_emergency')])['passed']

def test_fresh_acoustic_can_start_lateral_escape_without_a_lidar_track():
    e,s=fixture();s.return_tracker.tracks=[];e.sensor_age=.6
    rays=directions(8,3);ranges=np.full(24,10.);ranges[12]=1.8;e.echo_frame=ScanFrame(1.5,e.estimated_pos,rays,ranges,np.zeros(3));e.echo_age=0.
    cmd,_=s.filter(np.zeros(3),np.zeros(3));assert s.emergency_mode=='acoustic_emergency';assert 0<np.linalg.norm(cmd)<=.4
