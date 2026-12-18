"""A default change requires complete, intact acceptance evidence."""
import hashlib,json
from pathlib import Path
import pytest
from echorescue.neural_navigation import mission_default_is_multi

def write(lab,name,data):
 p=lab/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(data));return hashlib.sha256(p.read_bytes()).hexdigest()

def fixture(lab):
 source='echorescue_nav/multi_area.py';source_sha=write(lab,source,{'source':'fixed'})
 proto='experiments/multi_area_holdout_1/protocol.json';verdict='experiments/multi_area_holdout_1/verdict.json'
 ph=write(lab,proto,dict(source_sha256={source:source_sha}))
 data=dict(complete=True,promotion_ready=True,recorded=40,successful=40,collisions=0,cases=[dict(passed=True) for _ in range(40)],protocol_sha256=ph)
 vh=write(lab,verdict,data);write(lab,'artifact_manifest.json',{proto:ph,verdict:vh});return verdict,data

def test_missing_evidence_retains_original_default(tmp_path):
 assert not mission_default_is_multi(tmp_path)

@pytest.mark.parametrize('change',['incomplete','failed','collision','missing_case','changed_protocol','changed_source','tampered_verdict'])
def test_invalid_evidence_cannot_activate_default(tmp_path,change):
 verdict,data=fixture(tmp_path);assert mission_default_is_multi(tmp_path)
 if change=='changed_source':write(tmp_path,'echorescue_nav/multi_area.py',{'source':'changed'})
 elif change=='changed_protocol':write(tmp_path,'experiments/multi_area_holdout_1/protocol.json',{})
 else:
  if change=='incomplete':data['complete']=False
  elif change=='failed':data['cases'][0]['passed']=False
  elif change=='collision':data['collisions']=1
  elif change=='missing_case':data['cases'].pop()
  else:data['tampered']=True
  vh=write(tmp_path,verdict,data)
  if change!='tampered_verdict':
   manifest=json.loads((tmp_path/'artifact_manifest.json').read_text());manifest[verdict]=vh;write(tmp_path,'artifact_manifest.json',manifest)
 assert not mission_default_is_multi(tmp_path)


@pytest.mark.parametrize('extra,runner',[
 ([], 'scripts/multi_area_mission.py'),
 (['--single-area'], 'scripts/search_return_mission.py'),
 (['--room-exploration'], 'scripts/room_exploration_mission.py'),
 (['--room-recovery'], 'scripts/room_recovery_mission.py'),
 (['--family','double_crossing'], 'scripts/search_return_mission.py'),
])
def test_cli_default_and_explicit_rollback_route_correct_worker(tmp_path,monkeypatch,extra,runner):
 from echorescue import neural_navigation as nn
 lab=tmp_path/'lab';lab.mkdir();monkeypatch.setattr(nn,'LAB',lab);monkeypatch.setattr(nn,'OUTPUT',tmp_path/'output')
 monkeypatch.setattr(nn,'read_status',lambda:dict(available=True));monkeypatch.setattr(nn,'verify_bridge',lambda:None);monkeypatch.setattr(nn,'mission_default_is_multi',lambda:True)
 python=lab/'.venv/bin/python';python.parent.mkdir(parents=True);python.touch()
 catalog=lab/'experiments/simulation_release_1/frozen.json';catalog.parent.mkdir(parents=True);catalog.write_text(json.dumps(dict(cpu={'v6':{'families':['doorway','double_crossing']}})))
 names=['scripts/room_recovery_mission.py','scripts/room_recovery_live.py','echorescue_nav/room_recovery.py','echorescue_nav/room_static_safety.py','echorescue_nav/room_clutter_world.py','scripts/room_exploration_mission.py','echorescue_nav/room_exploration.py','echorescue_nav/room_world.py','scripts/room_exploration_live.py','scripts/search_return_mission.py','echorescue_nav/search_return.py','scripts/multi_area_mission.py','echorescue_nav/multi_area.py','scripts/multi_area_live.py'];manifest={}
 for name in names:
  file=lab/name;file.parent.mkdir(parents=True,exist_ok=True);file.write_text('fixed');manifest[name]=hashlib.sha256(file.read_bytes()).hexdigest()
 (lab/'artifact_manifest.json').write_text(json.dumps(manifest));seen=[]
 class Child:
  def wait(self):return 0
 def launch(command,**kwargs):seen.append(command);return Child()
 monkeypatch.setattr(nn.subprocess,'Popen',launch)
 nn.main(['mission',*extra]);assert seen[0][1]==runner
