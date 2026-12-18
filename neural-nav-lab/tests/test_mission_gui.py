"""Viewer observes the existing runner and defers only completed scenes."""
import json
from types import SimpleNamespace
from echorescue_nav.mission_gui import overlay,DeferredServer,MissionViewer

def test_overlay_uses_measured_data_without_synthesizing_map_or_route():
 run=dict(state='running',updated_at=1,family='doorway',mission_phase='return',path=[[1,2,3]],telemetry=dict(position=[1,2,3],goal=[0,0,2],route=[],lidar_hits=[[3,4,2]],acoustic_hits=[[4,5,2]],sensor_age_s=5.4,safety_mode='acoustic_emergency',recovery_mode='stale'))
 out=overlay(run,4);assert out['route']==[] and out['waypoint'] is None and out['lidar_world']==[[3,4,2]] and out['acoustic_world']==[[4,5,2]] and out['map_points']==[] and out['safety_mode']=='acoustic_emergency'
 assert overlay(dict(run,state='completed'),5,True)['phase']=='inspection'

def test_server_kept_only_after_successful_mission():
 calls=[];process=SimpleNamespace(terminate=lambda:calls.append('terminate'),wait=lambda timeout:12,kill=lambda:calls.append('kill'))
 p=DeferredServer(process,SimpleNamespace(can_inspect=lambda:True));p.terminate();assert p.wait(1)==0 and calls==[]
 p=DeferredServer(process,SimpleNamespace(can_inspect=lambda:False));p.terminate();assert p.wait(1)==12 and calls==['terminate']

def test_old_telemetry_cannot_trigger_inspection(tmp_path):
 v=MissionViewer(tmp_path/'view',tmp_path);v.gui=SimpleNamespace(poll=lambda:None);(tmp_path/'latest.json').write_text(json.dumps(dict(updated_at=v.started-1,state='completed')));assert not v.can_inspect()
 (tmp_path/'latest.json').write_text(json.dumps(dict(updated_at=v.started+1,state='completed')));assert v.can_inspect()
 (tmp_path/'latest.json').write_text(json.dumps(dict(updated_at=v.started+2,state='failed')));assert not v.can_inspect()

def test_gui_config_hides_only_client_view_and_removes_manual_play(tmp_path):
 v=MissionViewer(tmp_path/'view',tmp_path);env=v.configure();s=(v.output/'gui.config').read_text();assert 'WorldControl' not in s and 'EchoMissionView' in s and '1100' in s and 'ECHORESCUE_CUTAWAY_AUDIT' in env
