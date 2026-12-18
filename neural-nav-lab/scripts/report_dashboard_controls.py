"""Collect actual controls acceptance results without changing model benchmarks."""
from pathlib import Path
import json,hashlib,shutil,re,difflib
from echorescue_nav.mission_audit import verify_frozen
root=Path('/home/oles/projects/ECHORESCUE');here=Path(__file__).resolve().parents[1];dest=here/'results/dashboard-controls';dest.mkdir(exist_ok=True);e=dest/'evidence';e.mkdir(exist_ok=True);jobs=root/'artifacts/neural-navigation/dashboard-jobs';ids_file=dest/'observed-job-ids.json'
if not ids_file.exists():ids_file.write_text(json.dumps([p.parent.name for p in sorted(jobs.glob('*/job.json'))],indent=2)+'\n')
ids=json.loads(ids_file.read_text());assert len(ids)==4;rows=[];completed=[]
for id in ids:
 p=jobs/id;d=json.loads((p/'job.json').read_text());assert d['state'] in ['completed','stopped'];shutil.copy2(p/'job.json',e/(id+'-job.json'));shutil.copy2(p/'simulation.log',e/(id+'-simulation.log'));rows.append(d)
 if d['state']=='completed':
  reports=[]
  for line in (p/'simulation.log').read_text(errors='replace').splitlines():
   try:r=json.loads(line)
   except ValueError:continue
   if isinstance(r,dict) and 'passed' in r:reports.append(r)
  assert len(reports)==1;r=reports[0];assert r['passed'] and r['success'] and not r['collision'] and r['returned'] and r['settled'] and r['reset_count']==1 and r['contract_audit']['passed'];assert r['beacon_present']==(d['settings']['beacon']=='present') and r['beacon_found']==r['beacon_present'] and r['seed']==d['settings']['seed'];completed.append(r)
assert {(d['state'],d['settings']['backend'],d['settings']['beacon']) for d in rows}=={('completed','cpu','present'),('completed','cpu','absent'),('stopped','cpu','present'),('stopped','native','present')}
cleanup=json.loads((dest/'native-stop-cleanup.json').read_text());assert cleanup['passed'] and cleanup['active_survivors']==[]
for source,name in [('/tmp/dashboard-controls-full-tests.txt','full-tests.txt'),('/tmp/dashboard-controls-verified-tests.txt','final-controls-tests.txt'),('/tmp/dashboard-controls-verified-types.txt','control-types.txt'),('/tmp/dashboard-controls-final-mypy.txt','repo-types.txt')]:shutil.copy2(source,e/name)
assert '778 passed, 2 skipped' in (e/'full-tests.txt').read_text();assert '51 passed' in (e/'final-controls-tests.txt').read_text();assert 'Success: no issues found in 2 source files' in (e/'control-types.txt').read_text();assert 'Found 8 errors in 2 files' in (e/'repo-types.txt').read_text()
f=verify_frozen();protocol=json.loads((here/'experiments/search_return_2/protocol.json').read_text());assert all(hashlib.sha256((here/n).read_bytes()).hexdigest()==h for n,h in protocol['source_sha256'].items())
summary=dict(passed=True,application_tests=778,skipped=2,final_targeted_tests=51,control_and_bridge_typecheck='passed',repo_typecheck='8 errors in evidence_dwell.py and sim_integration.py, outside this change',browser_launched_jobs=rows,completed_cpu_missions=len(completed),completed_missions_without_collision=all(not r['collision'] for r in completed),native_stop_cleanup=cleanup,replay_observation=dict(method='Manual browser verification',speeds_selected=[4,.5],half_speed_start_frame=0,paused_frame=22,paused_step=89,frame_remained_fixed=True),navigation_frozen_files_verified=len(f['source_sha256']),mission_frozen_files_verified=len(protocol['source_sha256']),policy_sha256=f['model_sha256'])
(dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(e/'sha256.json').write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in e.iterdir() if p.is_file() and p.name!='sha256.json'},indent=2)+'\n')
base=here/'application-integration';diff=[]
for p in sorted((base/'overlay').rglob('*')):
 if not p.is_file() or '__pycache__' in p.parts:continue
 n=str(p.relative_to(base/'overlay'));before=base/'before'/n;diff.extend(difflib.unified_diff(before.read_text().splitlines(keepends=True) if before.exists() else [],p.read_text().splitlines(keepends=True),fromfile='before/'+n,tofile='after/'+n))
(base/'application.patch').write_text(''.join(diff))
(here/'DASHBOARD_CONTROLS_RESULTS.md').write_text('''# Dashboard simulation controls — actual acceptance

The local neural navigation page now starts and stops the frozen assigned-zone search-and-return simulator. Scenario, CPU/native backend, beacon state and exact integer seed are selectable. The page exposes only supported settings, rejects duplicate starts and owns only jobs it launches. Native mission choices remain doorway and crossing with LiDAR outage; the two-crossing mission is CPU-only.

## Executed checks

- **778 application tests passed, 2 skipped**. Final controls/dashboard regression: **51 passed**.
- A browser-launched CPU beacon-present mission completed, returned home, settled and passed its command audit without collision.
- A second CPU mission was cancelled from the page and recorded as stopped, not successful.
- A native Gazebo mission was launched from the page and stopped after real sensor/physics updates. All five captured process-group members (launcher, mission worker, Gazebo server and multiprocessing helpers) exited. No active survivors remained.
- A browser-launched CPU beacon-absent mission completed, correctly reported no beacon, returned, settled and passed its command audit without collision.
- Replay Play/Pause and 4×/0.5× selection were exercised in the browser. At half speed, playback advanced from frame 0; Pause held frame 22 / step 89 across subsequent status refreshes. Replay controls do not issue simulator commands.
- Local token/origin validation, malformed requests, unsupported settings, changed worker source, external-worker locking, cross-dashboard locking, group cancellation and graceful close were tested.

The control and CLI bridge modules pass mypy. The local repo-wide check still reports **8 errors in two files outside this change**: missing annotations in `evidence_dwell.py`, plus the installed `pymavlink` typing/ignore mismatch in `sim_integration.py`. Exact output is retained; the whole-repo type check is not claimed to pass.

The navigation controller's 135 frozen files, the mission executive's 4 frozen files and policy checksum remain unchanged. No model training, cloud resources or new dependencies were used. These are UI/process acceptance checks, not a new model qualification cohort. Prior navigation/mission benchmark verdicts and release archives are retained.

## Use

Open http://127.0.0.1:8000/neural-navigation. Choose settings and press **Start mission**. **Stop simulation** cancels only this dashboard's run. After completion, use **Play replay**, **Pause replay**, the timeline and playback speed. Start/Stop control the local simulator; replay controls change only visualization. There is no aircraft control endpoint.

Start the dashboard from the repository root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.dashboard --port 8000
scripts/run_offline_tests.sh tests/test_neural_controls.py tests/test_neural_navigation.py tests/test_replay_dashboard.py -q
```

A dashboard bound outside loopback has controls disabled. Graceful shutdown cleans up owned jobs. An abruptly killed server does not adopt the old worker on restart; the worker lock still prevents duplicate launches. Completed run telemetry remains available. Cancellation is not pause, landing or a successful return.

[Application guide](application-integration/overlay/docs/dashboard-simulation-controls.md) · [Exact acceptance summary](results/dashboard-controls/summary.json) · [Reviewable application patch](application-integration/application.patch)

Next: resolve the eight existing repo-wide type-check errors before claiming a fully green local type gate. Further model training is not required for these controls.

![Simulation controls with completed mission](results/dashboard-controls/controls-completed.png)

![Paused replay](results/dashboard-controls/replay-paused.png)
''');print(json.dumps({k:summary[k] for k in ['passed','application_tests','skipped','final_targeted_tests','completed_cpu_missions','navigation_frozen_files_verified','mission_frozen_files_verified']},indent=2))
