"""Cohort accounting must reject incomplete, duplicate and falsely covered rooms."""
import importlib.util,json
from pathlib import Path
import pytest
spec=importlib.util.spec_from_file_location('room_recovery_acceptance',Path('scripts/room_recovery_holdout.py'));h=importlib.util.module_from_spec(spec);spec.loader.exec_module(h)

def fixture(tmp_path,monkeypatch):
 monkeypatch.setattr(h,'ROOT',tmp_path);monkeypatch.setattr(h,'verify',lambda p:None);monkeypatch.setattr(h,'audit',lambda trace:dict(passed=trace[0]['safe']))
 p=dict(model_sha256='model',candidate_sha256={'echorescue_nav/room_recovery.py':'exec','echorescue_nav/room_world.py':'world','echorescue_nav/room_static_safety.py':'safety'},test_sha256={'echorescue_nav/room_clutter_world.py':'adapter','scripts/room_recovery_mission.py':'runner'},safety_profile='static_registered_points_v1',expected=20,jobs=[dict(name='job',backend='cpu',seed=100,count=10)])
 d=tmp_path/'job';d.mkdir();identity=dict(backend='cpu',seed=100,count=10,beacon='both',model_sha256='model',executive_sha256='exec',room_world_sha256='world',test_adapter_sha256='adapter',runner_sha256='runner',safety_sha256='safety');(d/'mission-identity.json').write_text(json.dumps(identity))
 rows=[]
 for seed in range(100,110):
  for present in [True,False]:rows.append(dict(safety_profile='static_registered_points_v1',clearance_certificates_passed=True,max_coverage_overstatement=.02,min_body_clearance_m=.4,recovery_events=[],seed=seed,beacon_present=present,control_trace=[dict(safe=True)],room_results=[dict(room=i,coverage=.9,completed_step=i+1) for i in range(3)],return_started_step=4,reference_coverage=dict(rooms_entered=[0,1,2],coverage_by_room=[.9]*3),coverage=dict(coverage_by_room=[.9]*3),passed=True,collision=False,reset_count=1,evaluation_scene=dict(variant='offset'),aborted=False,phase='complete',returned=True,settled=True,beacon_found=present,correct_search_result=True,steps=10,home_error_m=.1))
 (d/'mission-results.json').write_text(json.dumps(rows));(tmp_path/'protocol.json').write_text(json.dumps(p));return p

def change(tmp_path,func):
 f=tmp_path/'job/mission-results.json';r=json.loads(f.read_text());func(r);f.write_text(json.dumps(r))

def test_complete_and_missing_episode_accounting(tmp_path,monkeypatch):
 p=fixture(tmp_path,monkeypatch);assert h.report(p)['passed']
 change(tmp_path,lambda r:r.pop());v=h.report(p);assert not v['complete'] and not v['passed'] and len(v['missing'])==1

@pytest.mark.parametrize('bad',['duplicate','no_entry','false_coverage','late_search','unsafe','collision','reported_failure','coverage_bias','clearance','certificate'])
def test_bad_evidence_never_passes_cohort(tmp_path,monkeypatch,bad):
 p=fixture(tmp_path,monkeypatch)
 def edit(rows):
  r=rows[0]
  if bad=='duplicate':rows.append(r)
  elif bad=='no_entry':r['reference_coverage']['rooms_entered']=[0,1]
  elif bad=='false_coverage':r['reference_coverage']['coverage_by_room'][2]=.3
  elif bad=='late_search':r['room_results'][2]['completed_step']=5
  elif bad=='unsafe':r['control_trace'][0]['safe']=False
  elif bad=='collision':r['collision']=True
  elif bad=='coverage_bias':r['max_coverage_overstatement']=.11
  elif bad=='clearance':r['min_body_clearance_m']=.19
  elif bad=='certificate':r['clearance_certificates_passed']=False
  else:r['passed']=False
 change(tmp_path,edit);assert not h.report(p)['passed']
