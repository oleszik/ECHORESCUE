"""Collect actual application acceptance evidence, without modifying release gates."""
from pathlib import Path
import json,re,shutil,hashlib,difflib
root=Path('/home/oles/projects/ECHORESCUE');here=Path(__file__).resolve().parents[1];dest=here/'application-integration';e=dest/'evidence';e.mkdir(exist_ok=True)
for source,name in [('/tmp/echorescue-app-integrated-full-tests.txt','application-tests.txt'),('/tmp/echorescue-integration-targeted-correct-env.txt','targeted-tests.txt'),('/tmp/echorescue-final-integration-tests.txt','final-boundary-tests.txt'),('/tmp/echorescue-nav-after-integration-tests.txt','navigation-tests.txt'),('/tmp/echorescue-app-baseline-tests.txt','initial-test-environment-errors.txt')]:shutil.copy2(source,e/name)
assert '763 passed, 2 skipped' in (e/'application-tests.txt').read_text();assert '112 passed' in (e/'navigation-tests.txt').read_text();assert '6 passed' in (e/'final-boundary-tests.txt').read_text()
rows=[]
for p in sorted((root/'artifacts/neural-navigation').glob('20*.json')):
 d=json.loads(p.read_text());assert d['passed'] and d['info']['success'] and not d['info']['collision'] and d['contract_audit']['passed'];rows.append({k:d[k] for k in ['run_id','backend','profile','family','seed','passed','info','contract_audit','model_sha256','worker_sha256']});shutil.copy2(p,e/p.name)
assert len(rows)==2
r=root/'projects/neural_navigation/results/simulation_release_live';native=json.loads((r/'episode_1.json').read_text());assert native['success'] and not native['collision'] and native['recovery_trace_audit']['passed'];cut=json.loads((r/'cutaway_audit.json').read_text());assert cut['hidden_boundaries']==5 and cut['still_visible']==0 and cut['overlay_ready']
shutil.copy2(r/'episode_1.json',e/'native-application-episode.json');shutil.copy2(here/'results/application-integration-preservation.json',e/'preservation.json');shutil.copy2(root/'artifacts/neural-navigation-integration/worker-lock-check.json',e/'worker-lock-check.json')
assert 'already active' in Path('/tmp/echorescue-app-duplicate-view.log').read_text()
summary=dict(application_tests=763,skipped=2,navigation_tests=112,cpu_application_runs=rows,native_application_run={k:native[k] for k in ['success','collision','steps','min_dynamic_clearance','recovery_trace_audit']},cutaway=cut,cpu_and_native_duplicate_launches_rejected=True,preservation=json.loads((e/'preservation.json').read_text()),scope='Simulation integration only; independent grid rescue and ArduPilot mission controllers remain unchanged')
(e/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(e/'sha256.json').write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in e.iterdir() if p.is_file() and p.name!='sha256.json'},indent=2)+'\n')
diff=[]
for p in sorted((dest/'overlay').rglob('*')):
 if not p.is_file():continue
 n=str(p.relative_to(dest/'overlay'));before=dest/'before'/n;old=before.read_text().splitlines(keepends=True) if before.exists() else [];diff.extend(difflib.unified_diff(old,p.read_text().splitlines(keepends=True),fromfile='before/'+n,tofile='after/'+n))
(dest/'application.patch').write_text(''.join(diff))
(here/'APPLICATION_INTEGRATION.md').write_text('''# EchoRescue application integration — actual results

The qualified single-drone Simulation Release 1.0 is integrated into the application through `echorescue neural status`, `run` and `watch`, with a dedicated read-only dashboard at http://127.0.0.1:8000/neural-navigation.

- Full application regression: **763 passed, 2 skipped**. Final boundary checks: 6 passed; combined integration/dashboard tests: 36 passed.
- Navigation regression: **112 passed**. The existing 135 frozen controller files and policy checksum are unchanged.
- Application CPU doorway: goal reached in 335 steps, no collision, command audit passed.
- Application CPU crossing with LiDAR outage: goal reached in 187 steps, no collision, command audit passed.
- Native doorway through the application command: goal reached in 322 steps, no collision, command audit passed; minimum body clearance 0.378 m. Native timing/step counts differ from CPU runs.
- Five enclosing room surfaces hidden, zero still visible; measured sensor/map/route overlay active.
- Duplicate CPU and native launches rejected. Historical telemetry, route rotation and sensor toggles checked in the browser.
- Exactly three original app files edited; exact originals backed up. The other 361 original app files and all 13 original workspace files are unchanged. No unexpected fingerprint changes.

The first broad test invocation lacked the repository's local Node executable on PATH and reported 13 missing-Node failures. Running the project's existing `scripts/run_offline_tests.sh` resolved all of them without changing application behavior. An earlier attempt with the ML environment lacked OpenCV; the app tests use their configured `.venv-ros2` environment instead. No dependencies were installed.

[Application usage](application-integration/overlay/docs/neural-navigation-integration.md) · [Acceptance evidence](application-integration/evidence/summary.json) · [Reviewable patch](application-integration/application.patch)

The frozen release archive remains unchanged; this application adapter is a separate additive integration. Native `watch` uses the lab's simulator controller. It does not substitute neural commands into ArduPilot or qualify flight hardware, grid rescue behavior, multiple drones or realistic acoustic propagation.

Next: use the integrated demonstration and assess how navigation should serve application rescue tasks. A separate explicit mission-level evaluation would be needed before connecting it to survivor-search decisions; further model training is not required to use this release.

![Integrated measured perception and route](results/application-integration-view.png)
''');print(json.dumps({k:v for k,v in summary.items() if k not in ['cpu_application_runs','cutaway']},indent=2))
