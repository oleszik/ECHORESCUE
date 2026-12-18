import numpy as np
from types import SimpleNamespace
from echorescue_nav.conflict_scenes import make_scene,FAMILIES
from echorescue_nav.conflict_sensing import EchoSensor
from echorescue_nav.conflict_safety import BackupShield
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.geometry import room_boxes,directions
from echorescue_nav.dynamic_scenes import moving_collision

def test_seeded_scene_paths_and_nominal_conflict():
    for family in FAMILIES:
        for seed in range(6):
            s=make_scene(family,seed);assert s.serial()==make_scene(family,seed).serial()
            assert any(moving_collision(s.start+(s.goal-s.start)*min(t*.75/7.6,1),s.start+(s.goal-s.start)*min((t+.1)*.75/7.6,1),s.movers,t,t+.1) for t in np.arange(0,10,.1))
            for t in np.linspace(0,120,300):
                p=s.movers[0].position(t);assert np.all(p[:2]>.6) and np.all(p[:2]<9.4)

def test_echo_independent_of_lidar_and_timestamp():
    sensor=EchoSensor(9);boxes=room_boxes(np.array([10,10,4]));p=np.array([5.,5.,2.])
    f=sensor.measure(1.,p,p,np.eye(3),boxes);assert f.stamp==1 and len(f.ranges)==24
    assert sensor.measure(1.,p,p,np.eye(3),np.empty((0,2,3))) is f
    assert sensor.measure(1.1,p,p,np.eye(3),boxes).stamp==1.1

def test_backup_rejects_stale_acoustic_even_with_near_return():
    rays=directions(8,3);f=ScanFrame(0.,np.array([5.,5.,2.]),rays,np.ones(24),np.zeros(3))
    e=SimpleNamespace(frame=f,sensor_age=1.,estimated_pos=f.position,echo_frame=f,echo_age=.21)
    shield=BackupShield(e);cmd,_=shield.filter(np.ones(3),np.zeros(3));assert np.array_equal(cmd,np.zeros(3));assert shield.backup_mode=='hold'

def test_stale_lidar_never_drives_backup_cloud():
    rays=directions(8,3);p=np.array([5.,5.,2.]);old=ScanFrame(0.,p,rays,np.ones(24),np.zeros(3));fresh=ScanFrame(1.,p,rays,np.full(24,10.),np.zeros(3))
    e=SimpleNamespace(frame=old,sensor_age=1.,estimated_pos=p,echo_frame=fresh,echo_age=0.)
    shield=BackupShield(e);cmd,_=shield.filter(np.ones(3),np.zeros(3));assert np.array_equal(cmd,np.zeros(3));assert shield.proxy.frame is fresh

def test_independent_auditor_rejects_modality_and_speed_violations():
    from echorescue_nav.conflict_audit import audit
    row=dict(lidar_age=1.,control_frame_stamp=0.,control_frame_valid=True,echo_age=0.,echo_valid=True,mode='acoustic',safe_command=[.2,0.,0.])
    assert audit([row],True)['passed']
    assert not audit([row],False)['passed']
    assert not audit([dict(row,echo_age=.3)],True)['passed']
    assert not audit([dict(row,safe_command=[.41,0,0])],True)['passed']

def test_fresh_acoustic_backup_is_bounded_and_independent():
    rays=directions(8,3);p=np.array([5.,5.,2.]);ranges=np.full(24,10.);ranges[12]=1.5
    old=ScanFrame(0.,p,rays,np.ones(24),np.zeros(3));fresh=ScanFrame(1.,p,rays,ranges,np.zeros(3))
    e=SimpleNamespace(frame=old,sensor_age=1.,estimated_pos=p,echo_frame=fresh,echo_age=0.)
    shield=BackupShield(e);cmd,_=shield.filter(np.ones(3),np.zeros(3));assert 0<np.linalg.norm(cmd)<=.4
    e.echo_age=.3;cmd,_=shield.filter(np.ones(3),np.zeros(3));assert np.array_equal(cmd,np.zeros(3))

def test_healthy_lidar_command_matches_preserved_guard():
    from echorescue_nav.outage_safety import RecoveryShield
    rays=directions(16,3);p=np.array([5.,5.,2.]);f=ScanFrame(1.,p,rays,np.full(len(rays),10.),np.zeros(3));e=SimpleNamespace(frame=f,sensor_age=.1,estimated_pos=p)
    old=RecoveryShield(e);new=BackupShield(e)
    for command in [np.array([.3,.2,0.]),np.zeros(3),np.array([-.5,0.,.2])]:
        a,_=old.filter(command,np.zeros(3));b,_=new.filter(command,np.zeros(3));assert np.array_equal(a,b)
