"""Dashboard job ownership, cancellation, validation and HTTP boundaries."""
import fcntl,hashlib,json,os,subprocess,sys,threading,time
from pathlib import Path
from urllib.request import Request,urlopen
from urllib.error import HTTPError
import pytest
from echorescue import neural_controls as nc,dashboard
from echorescue.config import SimulationConfig
from echorescue.replay import generate_replay

@pytest.mark.parametrize('settings',[{'scenario':'rooms_recovery','multi_area':True},{'scenario':'rooms','multi_area':True},{'multi_area':'yes'},{'seed':True},{'seed':-1},{'seed':1.5},{'seed':2**54},{'scenario':[]},{'scenario':'../../world'},{'command':'rm'},{'backend':'hardware'},{'backend':'native','scenario':'double_crossing'},{'gazebo_window':True},{'backend':'native','gazebo_window':'yes'}])
def test_invalid_settings_never_become_commands(settings):
 with pytest.raises(ValueError):nc.validate_settings(settings)

def prepare(tmp_path,monkeypatch,program):
 lab=tmp_path/'projects/neural_navigation';(lab/'scripts').mkdir(parents=True);(lab/'echorescue_nav').mkdir()
 names=['scripts/room_recovery_mission.py','scripts/room_recovery_live.py','echorescue_nav/room_recovery.py','echorescue_nav/room_static_safety.py','echorescue_nav/room_clutter_world.py','scripts/room_exploration_mission.py','echorescue_nav/room_exploration.py','echorescue_nav/room_world.py','scripts/room_exploration_live.py','scripts/multi_area_mission.py','echorescue_nav/multi_area.py','scripts/multi_area_live.py','scripts/search_return_mission.py','echorescue_nav/search_return.py','scripts/search_return_live.py','echorescue_nav/mission_gui.py','gui_mission_view/build/libEchoMissionView.so']
 for n in names:
  (lab/n).parent.mkdir(parents=True,exist_ok=True);(lab/n).write_text('fixed')
 (lab/'artifact_manifest.json').write_text(json.dumps({n:hashlib.sha256(b'fixed').hexdigest() for n in names}))
 monkeypatch.setattr(nc,'read_status',lambda root:dict(available=True,mission_qualification={'status':'passed_assigned_zone_mission_gates'}));monkeypatch.setattr(nc,'verify_bridge',lambda lab:None)
 original=subprocess.Popen;seen=[]
 def launch(command,**kwargs):
  seen.append(command);return original([sys.executable,'-c',program],**kwargs)
 monkeypatch.setattr(nc.subprocess,'Popen',launch)
 return nc.SimulationControls(tmp_path),seen

def wait_done(c):
 deadline=time.monotonic()+8
 while c.snapshot()['active'] and time.monotonic()<deadline:time.sleep(.02)
 assert not c.snapshot()['active'];return c.snapshot()['job']

def test_completion_and_argument_mapping(tmp_path,monkeypatch):
 c,seen=prepare(tmp_path,monkeypatch,'pass')
 try:
  c.start(dict(scenario='crossing_loss',backend='cpu',beacon='absent',seed=25000000000));assert wait_done(c)['state']=='completed';assert seen[0][-9:]==['--family','crossing_loss','--backend','cpu','--beacon','absent','--seed','25000000000','--single-area']
 finally:c.close()

def test_stop_cleans_owned_process_group_and_releases_claim(tmp_path,monkeypatch):
 code="import subprocess,sys,time; p=subprocess.Popen([sys.executable,'-c','import time; time.sleep(60)']); open('child.pid','w').write(str(p.pid)); time.sleep(60)"
 c,_=prepare(tmp_path,monkeypatch,code);c.start({})
 try:
  end=time.monotonic()+3
  while not (tmp_path/'child.pid').exists() and time.monotonic()<end:time.sleep(.02)
  child=int((tmp_path/'child.pid').read_text())
  with pytest.raises(RuntimeError,match='already active'):c.start({})
  other=nc.SimulationControls(tmp_path)
  with pytest.raises(RuntimeError,match='outside'):other.start({})
  other.close()
  c.stop();assert wait_done(c)['state']=='stopped'
  p=Path('/proc')/str(child)
  assert not p.exists() or p.joinpath('stat').read_text().split()[2]=='Z'
  with (tmp_path/'artifacts/neural-navigation/dashboard-controller.lock').open('r') as lock:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 finally:c.close()

def test_external_worker_is_never_owned_or_stopped(tmp_path,monkeypatch):
 c,_=prepare(tmp_path,monkeypatch,'pass');folder=tmp_path/'artifacts/neural-navigation';folder.mkdir(parents=True)
 with (folder/'worker.lock').open('w') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);assert c.snapshot()['external_active']
  with pytest.raises(RuntimeError,match='outside'):c.start({})
  assert not c.stop()['active']
 c.close()

def test_changed_mission_is_rejected_before_spawn(tmp_path,monkeypatch):
 c,seen=prepare(tmp_path,monkeypatch,'pass');(tmp_path/'projects/neural_navigation/echorescue_nav/search_return.py').write_text('changed')
 with pytest.raises(ValueError,match='changed'):c.start({})
 assert seen==[];c.close()

def test_server_close_stops_its_job(tmp_path,monkeypatch):
 c,_=prepare(tmp_path,monkeypatch,'import time;time.sleep(60)');c.start({});c.close();assert c.snapshot()['job']['state']=='stopped' and not c.snapshot()['enabled']

def test_control_http_requires_local_origin_token_and_bounded_json(tmp_path,monkeypatch):
 monkeypatch.setattr(dashboard,'REPOSITORY_ROOT',tmp_path);p=tmp_path/'replay.json';p.write_text(json.dumps(generate_replay(SimulationConfig(max_steps=3))))
 def start(self,data):nc.validate_settings(data);return dict(self.snapshot(),accepted=True)
 monkeypatch.setattr(nc.SimulationControls,'start',start);s=dashboard.create_server(p,port=0);t=threading.Thread(target=s.serve_forever,daemon=True);t.start();base=f'http://127.0.0.1:{s.server_port}'
 def post(data,origin=base,token=None,host=None):
  headers={'Content-Type':'application/json','Origin':origin,'X-EchoRescue-Token':token or ''}
  if host:headers['Host']=host
  return urlopen(Request(base+'/api/neural-navigation/start',data=data,headers=headers))
 try:
  token=json.load(urlopen(base+'/api/neural-navigation/controls'))['token']
  for kwargs in [{},{'token':token,'origin':'http://elsewhere.test'},{'token':token,'host':'elsewhere.test','origin':'http://elsewhere.test'},{'token':'é'},{'token':token,'host':'[','origin':'http://['}]:
   with pytest.raises(HTTPError) as e:post(b'{}',**kwargs)
   assert e.value.code==403
  for data in [b'{bad',b' '*4097,b'{"seed":true}',b'{"command":"anything"}']:
   with pytest.raises(HTTPError) as e:post(data,token=token)
   assert e.value.code==400
  assert post(b'{}',token=token).status==202
  assert json.load(urlopen(base+'/replay.json'))['schema_version']
 finally:s.shutdown();t.join();s.server_close()


def test_completed_viewer_is_reported_as_inspection(tmp_path):
 c=nc.SimulationControls(tmp_path);c.job=dict(state='running',started_at=1,settings={'gazebo_window':True});c.process=object()
 folder=tmp_path/'artifacts/neural-navigation';folder.mkdir(parents=True);(folder/'gazebo-view.json').write_text(json.dumps(dict(state='inspection',updated_at=2)))
 assert c.snapshot()['job']['state']=='viewing' and c.job['state']=='running'
 c.process=None;c.close()


def test_closing_verified_inspection_keeps_completed_mission(tmp_path,monkeypatch):
 c,_=prepare(tmp_path,monkeypatch,'import time;time.sleep(60)');c.start({'backend':'native','gazebo_window':True})
 folder=tmp_path/'artifacts/neural-navigation';now=time.time();(folder/'gazebo-view.json').write_text(json.dumps(dict(state='inspection',updated_at=now)));(folder/'latest.json').write_text(json.dumps(dict(state='completed',passed=True,run_id='new',updated_at=now)))
 c.stop();job=wait_done(c);assert job['state']=='completed' and job['closing_completed_view'];c.close()


def test_old_result_cannot_turn_cancel_into_completed(tmp_path,monkeypatch):
 c,_=prepare(tmp_path,monkeypatch,'import time;time.sleep(60)');c.start({'backend':'native','gazebo_window':True});folder=tmp_path/'artifacts/neural-navigation'
 (folder/'gazebo-view.json').write_text(json.dumps(dict(state='inspection',updated_at=time.time())));(folder/'latest.json').write_text(json.dumps(dict(state='completed',passed=True,run_id='old',updated_at=0)))
 c.stop();assert wait_done(c)['state']=='stopped';c.close()


def test_multi_area_is_opt_in_and_integrity_checked(tmp_path,monkeypatch):
 c,seen=prepare(tmp_path,monkeypatch,'pass')
 try:
  assert not nc.validate_settings({})['multi_area']
  c.start({'multi_area':True});assert wait_done(c)['state']=='completed'
  assert '--multi-area' in seen[0]
  (tmp_path/'projects/neural_navigation/echorescue_nav/multi_area.py').write_text('changed')
  with pytest.raises(ValueError,match='changed'):c.start({'multi_area':True})
  assert len(seen)==1
 finally:c.close()


def test_server_default_uses_verified_cohort_and_explicit_opt_out(tmp_path,monkeypatch):
 c,seen=prepare(tmp_path,monkeypatch,'pass');monkeypatch.setattr(nc,'mission_default_is_multi',lambda lab:True)
 try:
  c.start({});assert wait_done(c)['state']=='completed';assert '--multi-area' in seen[0]
  c.start({'multi_area':False});assert wait_done(c)['state']=='completed';assert '--multi-area' not in seen[1] and '--single-area' in seen[1]
  c.start({'scenario':'double_crossing'});assert wait_done(c)['state']=='completed';assert '--single-area' in seen[2]
 finally:c.close()


def test_room_mission_dispatch_and_source_integrity(tmp_path,monkeypatch):
 c,seen=prepare(tmp_path,monkeypatch,'pass')
 try:
  c.start({'scenario':'rooms'});assert wait_done(c)['state']=='completed'
  assert '--room-exploration' in seen[0] and '--single-area' in seen[0]
  (tmp_path/'projects/neural_navigation/echorescue_nav/room_world.py').write_text('changed')
  with pytest.raises(ValueError,match='changed'):c.start({'scenario':'rooms'})
  assert len(seen)==1
 finally:c.close()


def test_revised_static_room_dispatch_is_explicit_and_integrity_checked(tmp_path,monkeypatch):
 c,seen=prepare(tmp_path,monkeypatch,'pass')
 try:
  c.start({'scenario':'rooms_recovery'});assert wait_done(c)['state']=='completed'
  assert '--room-recovery' in seen[0] and '--single-area' in seen[0]
  (tmp_path/'projects/neural_navigation/echorescue_nav/room_static_safety.py').write_text('changed')
  with pytest.raises(ValueError,match='changed'):c.start({'scenario':'rooms_recovery'})
  assert len(seen)==1
 finally:c.close()
