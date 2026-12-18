"""Integration boundary tests: no ML imports, fail-closed launch and read-only telemetry."""
import hashlib,json,threading,time
from pathlib import Path
from urllib.request import urlopen
import pytest
from echorescue import neural_navigation as nn
from echorescue import cli,dashboard
from echorescue.replay import generate_replay
from echorescue.config import SimulationConfig

def fixture(root):
    lab=root/'projects/neural_navigation';m=lab/'models/simulation_release_1';m.mkdir(parents=True)
    (lab/'models/qualified_default.json').write_text(json.dumps({'model_dir':'models/simulation_release_1'}))
    (m/'candidate.json').write_text(json.dumps(dict(status='passed_simulation_release_gates',runtime='mission_v15',release='Simulation Release 1.0',model_sha256='abc',scope='simulator',qualification={'cpu_goals':560})))
    return lab

def test_missing_and_unqualified_release_are_unavailable(tmp_path):
    assert not nn.read_status(tmp_path)['available'];lab=fixture(tmp_path)
    p=lab/'models/simulation_release_1/candidate.json';d=json.loads(p.read_text());d['status']='pending_simulation_release_install';p.write_text(json.dumps(d));assert not nn.read_status(tmp_path)['available']

def test_model_path_cannot_escape_lab(tmp_path):
    lab=fixture(tmp_path);(lab/'models/qualified_default.json').write_text('{"model_dir":"../../outside"}');assert not nn.read_status(tmp_path)['available']

def test_stale_telemetry_and_history_identity(tmp_path):
    fixture(tmp_path);out=tmp_path/'artifacts/neural-navigation';out.mkdir(parents=True);d=dict(schema='echorescue.neural-navigation.v1',run_id='20261127T100000-12',state='running',updated_at=time.time()-30);(out/'latest.json').write_text(json.dumps(d));assert nn.read_status(tmp_path)['run']['stale'];assert nn.read_history(tmp_path)['samples']==[]
    d['state']='completed';(out/'latest.json').write_text(json.dumps(d));(out/(d['run_id']+'.json')).write_text(json.dumps(dict(d,samples=[{'step':1}])));assert nn.read_history(tmp_path)['samples']==[{'step':1}]
    d['run_id']='../../private';(out/'latest.json').write_text(json.dumps(d));assert nn.read_history(tmp_path)['samples']==[]

def test_modified_worker_refuses_launch(tmp_path):
    lab=fixture(tmp_path);(lab/'scripts').mkdir();names=['scripts/application_bridge.py','scripts/gazebo_qualified_live.py']
    for n in names:(lab/n).write_text('original')
    (lab/'artifact_manifest.json').write_text(json.dumps({n:hashlib.sha256(b'original').hexdigest() for n in names}));nn.verify_bridge(lab);(lab/names[0]).write_text('changed')
    with pytest.raises(ValueError,match='changed'):nn.verify_bridge(lab)

def test_cli_dispatch_and_original_parser(monkeypatch):
    calls=[];monkeypatch.setattr(nn,'main',lambda args:calls.append(args));cli.main(['neural','status']);assert calls==[['status']];assert cli.build_parser().parse_args([]).drones==2

def test_dashboard_routes_are_read_only_and_keep_replays(tmp_path,monkeypatch):
    fixture(tmp_path);monkeypatch.setattr(dashboard,'REPOSITORY_ROOT',tmp_path);p=tmp_path/'replay.json';p.write_text(json.dumps(generate_replay(SimulationConfig(max_steps=3))))
    server=dashboard.create_server(p,port=0);t=threading.Thread(target=server.serve_forever,daemon=True);t.start();base=f'http://127.0.0.1:{server.server_address[1]}'
    try:
        assert json.load(urlopen(base+'/api/neural-navigation'))['available']
        assert json.load(urlopen(base+'/replay.json'))['schema_version']
        assert b'Perception and flight route' in urlopen(base+'/neural-navigation').read()
        assert b'latest' in urlopen(base+'/neural-navigation.js').read()
        assert json.load(urlopen(base+'/api/neural-navigation/history'))['samples']==[]
    finally:server.shutdown();t.join();server.server_close()


def test_room_clutter_evaluation_is_reported_separately_from_default(tmp_path):
 lab=fixture(tmp_path);p=lab/'experiments/room_clutter_holdout_1/verdict.json';p.parent.mkdir(parents=True)
 p.write_text(json.dumps(dict(complete=True,passed=False,recorded=20,expected=20,successful=2,collisions=0,cases=[{'private_raw_trace':'omitted'}])))
 status=nn.read_status(tmp_path);assert status['available']
 assert status['room_clutter_qualification']==dict(complete=True,passed=False,recorded=20,expected=20,successful=2,collisions=0)
 p.write_text('{broken');assert nn.read_status(tmp_path)['room_clutter_qualification'] is None


def test_revised_room_outcome_has_separate_status(tmp_path):
 lab=fixture(tmp_path);p=lab/'experiments/room_recovery_holdout_1/verdict.json';p.parent.mkdir(parents=True)
 p.write_text(json.dumps(dict(complete=True,passed=True,recorded=20,expected=20,successful=20,collisions=0,cases=[])))
 status=nn.read_status(tmp_path);assert status['room_recovery_qualification']['successful']==20
 assert status['room_clutter_qualification'] is None
