"""Acceptance accounting must reject missing, duplicate and unsafe episodes."""
import importlib.util,json
from pathlib import Path
import pytest
spec=importlib.util.spec_from_file_location('multi_holdout',Path('scripts/multi_area_holdout.py'))
h=importlib.util.module_from_spec(spec);spec.loader.exec_module(h)

def cohort(tmp_path,monkeypatch):
 monkeypatch.setattr(h,'ROOT',tmp_path);monkeypatch.setattr(h,'verify',lambda p:None);monkeypatch.setattr(h,'audit',lambda trace:dict(passed=trace==['safe']))
 p=dict(model_sha256='model',source_sha256={'echorescue_nav/multi_area.py':'executive','scripts/multi_area_mission.py':'runner'},jobs=[])
 for i in range(10):
  j=dict(name=str(i),profile='v6',family='doorway',backend='cpu',seed=i*2,count=2);p['jobs'].append(j);d=tmp_path/str(i);d.mkdir()
  identity=dict(j,beacon='both',model_sha256='model',executive_sha256='executive',runner_sha256='runner');(d/'mission-identity.json').write_text(json.dumps(identity))
  rows=[]
  for seed in range(j['seed'],j['seed']+2):
   for beacon in [True,False]:rows.append(dict(seed=seed,beacon_present=beacon,passed=True,collision=False,control_trace=['safe'],area_results=[dict(area_index=a,completed_step=a+1) for a in range(3)],return_started_step=4,returned=True,settled=True,correct_search_result=True,reset_count=1,aborted=False,phase='complete',beacon_found=beacon,steps=10,home_error_m=.1))
  for r in rows:r['control_trace']=[dict(control_sensor_age=.1)]
  (d/'mission-results.json').write_text(json.dumps(rows))
 monkeypatch.setattr(h,'audit',lambda trace:dict(passed=not trace[0].get('unsafe',False)))
 (tmp_path/'protocol.json').write_text(json.dumps(p));return p

def mutate(tmp_path,func):
 f=tmp_path/'0/mission-results.json';rows=json.loads(f.read_text());func(rows);f.write_text(json.dumps(rows))

def test_complete_cohort_can_pass_but_missing_cannot(tmp_path,monkeypatch):
 p=cohort(tmp_path,monkeypatch);assert h.report(p)['promotion_ready']
 mutate(tmp_path,lambda rows:rows.pop());v=h.report(p);assert not v['complete'] and not v['passed'] and len(v['missing'])==1

@pytest.mark.parametrize('kind',['duplicate','unsafe','reset','order','collision','reported_failure'])
def test_invalid_episode_prevents_promotion(tmp_path,monkeypatch,kind):
 p=cohort(tmp_path,monkeypatch)
 def change(rows):
  r=rows[0]
  if kind=='duplicate':rows.append(r)
  elif kind=='unsafe':r['control_trace'][0]['unsafe']=True
  elif kind=='reset':r['reset_count']=2
  elif kind=='order':r['area_results'][2]['completed_step']=5
  elif kind=='collision':r['collision']=True
  else:r['passed']=False
 mutate(tmp_path,change);assert not h.report(p)['promotion_ready']

def test_altered_candidate_identity_is_rejected(tmp_path,monkeypatch):
 p=cohort(tmp_path,monkeypatch);f=tmp_path/'0/mission-identity.json';x=json.loads(f.read_text());x['executive_sha256']='changed';f.write_text(json.dumps(x))
 with pytest.raises(AssertionError):h.report(p)
