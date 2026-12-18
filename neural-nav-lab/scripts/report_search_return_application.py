"""Application acceptance uses only missions matching the final executive hash."""
import json,hashlib,shutil
from pathlib import Path
root=Path('/home/oles/projects/ECHORESCUE');here=Path(__file__).resolve().parents[1];protocol=json.loads((here/'experiments/search_return_2/protocol.json').read_text());out=here/'experiments/search_return_2/application_acceptance';out.mkdir(exist_ok=True);rows=[]
for p in sorted((root/'artifacts/neural-navigation/missions').glob('*/mission-identity.json')):
 i=json.loads(p.read_text())
 if i['executive_sha256']!=protocol['source_sha256']['echorescue_nav/search_return.py'] or i['runner_sha256']!=protocol['source_sha256']['scripts/search_return_mission.py']:continue
 a=json.loads((p.parent/'mission-results.json').read_text());assert len(a)==1;r=a[0];assert r['passed'] and r['contract_audit']['passed'] and r['reset_count']==1 and not r['collision'];name=p.parent.name
 shutil.copy2(p,out/(name+'-identity.json'));shutil.copy2(p.parent/'mission-results.json',out/(name+'-results.json'));rows.append({k:r[k] for k in ['backend','beacon_present','beacon_found','success','collision','returned','settled','reset_count','steps','home_error_m','hold_drift_m','hold_final_speed_m_s','contract_audit']})
assert len(rows)==3 and {(r['backend'],r['beacon_present']) for r in rows}=={('cpu',True),('cpu',False),('native',False)}
for src,name in [('/tmp/search-return-application-tests.txt','application-tests.txt'),('/tmp/search-return-installed-final-tests.txt','installed-navigation-tests.txt'),('/tmp/search-return-final-application-boundary-tests.txt','application-boundary-tests.txt'),('/tmp/search-return-boundary-tests.txt','mission-boundary-tests.txt')]:shutil.copy2(src,out/name)
assert '763 passed, 2 skipped' in (out/'application-tests.txt').read_text();assert '121 passed' in (out/'installed-navigation-tests.txt').read_text();assert '36 passed' in (out/'application-boundary-tests.txt').read_text();assert '9 passed' in (out/'mission-boundary-tests.txt').read_text()
d=dict(passed=True,application_missions=rows,application_tests=763,skipped=2,installed_navigation_tests=121,application_boundary_tests=36,mission_boundary_tests=9,model_sha256=protocol['model_sha256']);(out/'summary.json').write_text(json.dumps(d,indent=2)+'\n');(out/'sha256.json').write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file() and p.name!='sha256.json'},indent=2)+'\n');print(json.dumps(d,indent=2))
