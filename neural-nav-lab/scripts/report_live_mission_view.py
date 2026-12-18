"""Record actual live-view acceptance without rewriting model qualifications."""
from pathlib import Path
import json,hashlib,shutil,difflib
from echorescue_nav.mission_audit import verify_frozen,audit
here=Path(__file__).resolve().parents[1];root=Path('/home/oles/projects/ECHORESCUE');out=here/'results/live-full-mission-view';out.mkdir(exist_ok=True);e=out/'quality';e.mkdir(exist_ok=True)
for src,name in [('/tmp/mission-view-full-app-tests.txt','app-tests.txt'),('/tmp/mission-view-full-nav-tests.txt','nav-tests.txt'),('/tmp/mission-view-final-targeted.txt','targeted-tests.txt'),('/tmp/mission-view-final-uncached-types.txt','types.txt'),('/tmp/mission-view-app-compile.txt','compile.txt'),('/tmp/mission-view-final-build.txt','plugin-build.txt')]:shutil.copy2(src,e/name)
assert '783 passed, 2 skipped' in (e/'app-tests.txt').read_text();assert '125 passed' in (e/'nav-tests.txt').read_text();assert '56 passed' in (e/'targeted-tests.txt').read_text();assert 'Success: no issues found in 64 source files' in (e/'types.txt').read_text();assert not (e/'compile.txt').read_text()
f=verify_frozen();protocol=json.loads((here/'experiments/search_return_2/protocol.json').read_text());assert all(hashlib.sha256((here/n).read_bytes()).hexdigest()==h for n,h in protocol['source_sha256'].items())
legacy=json.loads((here/'releases/manifest.json').read_text());old={n:h for n,h in legacy.items() if n.startswith('gui_cutaway/')};assert old and all(hashlib.sha256((here/n).read_bytes()).hexdigest()==h for n,h in old.items())
rows=[]
for case in ['doorway','outage']:
 p=out/case;row=json.loads((p/'mission-results.json').read_text())[0];assert row['passed'] and not row['collision'] and row['beacon_found'] and row['returned'] and row['settled'] and row['reset_count']==1;assert audit(row['control_trace'])['passed'];a=json.loads((p/'cutaway-audit.json').read_text());assert a['hidden_boundaries']==5 and a['still_visible']==0 and a['overlay_ready'];rows.append(dict(case=case,steps=row['steps'],home_error_m=row['home_error_m'],collision=False,passed=True))
cancel=json.loads((out/'gui-exit/summary.json').read_text());assert cancel['passed'] and not cancel['active_survivors'] and cancel['worker_lock_released']
files=['echorescue_nav/mission_gui.py','scripts/search_return_live.py','gui_mission_view/MissionView.cc','gui_mission_view/EchoMissionView.qml','gui_mission_view/CMakeLists.txt','gui_mission_view/resources.qrc','gui_mission_view/build/libEchoMissionView.so'];viewer_hash={n:hashlib.sha256((here/n).read_bytes()).hexdigest() for n in files}
summary=dict(passed=True,app_tests=783,skipped=2,navigation_and_view_tests=125,targeted_app_tests=56,typed_source_files=64,compile_passed=True,viewer_cases=rows,early_gui_exit_cleanup_passed=True,completed_scene_worker_lock_verified=json.loads((out/'doorway/summary.json').read_text())['inspection_worker_lock_held'],legacy_viewer_hashes_verified=len(old),frozen_navigation_files=len(f['source_sha256']),frozen_mission_files=len(protocol['source_sha256']),model_sha256=f['model_sha256'],viewer_sha256=viewer_hash)
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(out/'sha256.json').write_text(json.dumps({str(p.relative_to(out)):hashlib.sha256(p.read_bytes()).hexdigest() for p in out.rglob('*') if p.is_file() and p.name!='sha256.json'},indent=2)+'\n')
base=here/'application-integration';diff=[]
for p in sorted((base/'overlay').rglob('*')):
 if not p.is_file() or '__pycache__' in p.parts:continue
 n=str(p.relative_to(base/'overlay'));before=base/'maintenance-before'/n
 if not before.exists():before=base/'before'/n
 diff.extend(difflib.unified_diff(before.read_text().splitlines(keepends=True) if before.exists() else [],p.read_text().splitlines(keepends=True),fromfile='before/'+n,tofile='after/'+n))
(base/'application.patch').write_text(''.join(diff))
(here/'LIVE_FULL_MISSION_VIEW_RESULTS.md').write_text('''# Live Gazebo window for full missions — actual results

The dashboard and CLI can now open a native Gazebo window for the entire assigned-zone search-and-return mission, rather than only the older one-way viewer. The scene has a GUI-only room cutaway, measured LiDAR/acoustic returns, planned route, flown trail, mission phase, recovery mode and the current requested navigation goal. No occupancy map or actor future is invented by the overlay. After return and stable hold, the native scene stays paused for inspection.

## Actual verification

- **783 application tests passed, 2 skipped**; final targeted application/dashboard tests: **56 passed**.
- **125 navigation/viewer tests passed**.
- Uncached repository-wide mypy: **64 source files clean**. Compile check passed.
- Native doorway mission with live window: **passed**, 686 steps, zero collisions, beacon confirmed, returned and settled; home error 4.47 cm; command audit passed.
- Native crossing/LiDAR-outage mission with live window: **passed**, 473 steps, zero collisions, beacon confirmed, returned and settled; home error 5.54 cm; command audit passed. Maximum control LiDAR age 5.4 s; 73 stale-LiDAR cycles used acoustic emergency authority.
- Both GUI render audits show **five hidden enclosing surfaces, zero still visible**, with telemetry overlays active. The original floor and internal obstacles remain visible. Final outage scene is open and paused for inspection.
- Exiting only the owned Gazebo GUI during a live run cancelled the mission and cleaned up all captured process-group members. The worker lock was released.
- Completed inspection retains the worker lock, blocking a second CLI job from replacing its telemetry. Closing a verified completed view preserves the completed mission; real-process regression tests cover interrupt exit statuses and reject stale results.

Development caught a presentation edge case: the first preview's completed mission stayed valid, but its dashboard job was labeled stopped on viewer closure. Closing a completed inspection is now classified separately from cancelling an unfinished mission. Reloading the page also restores active job settings instead of showing inactive defaults. The first preview's raw job state remains in the application artifacts; it was not rewritten.

## Architecture and scope

The 135 frozen navigation files, four frozen mission files, policy checksum, and legacy viewer source/binary hashes are unchanged. A separate adapter attaches the new GUI to the native server, waits for a valid cutaway before control starts, and retains the paused server only after successful mission completion. The original runner still controls physics stepping, sensors, model inference, safety checks and mission execution. Renderer load can change native timing/trajectories; these two demonstrations do not enlarge the original qualification cohorts. No training or new dependencies were needed.

The GUI overlays and visibility changes exist only in the client rendering process; collision geometry and server-side sensor visibility are unchanged. The marker follows the requested goal, switching to HOME on return. The panel labels stale LiDAR and acoustic authority accurately. It does not claim stale sensing always means zero motion. Browser replay changes recorded browser visualization only; it does not rewind the paused native world.

## Use and reproduce

Open http://127.0.0.1:8000/neural-navigation. Choose **Native Gazebo**, enable **Open live Gazebo window**, select a supported scenario/beacon/seed, then **Start mission**. During the mission, Stop or closing the main native window cancels it. After completion, **Close Gazebo view** releases the viewer/job while keeping the recorded result. Close the floating panel only if you intend to hide its overlays; use the main window or dashboard to end the viewer.

From the application root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --backend native --gazebo-window
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --profile near --family crossing_loss --backend native --gazebo-window
```

The optional GUI supports one fresh mission per job; existing headless/batch evaluation and the original `neural watch` remain unchanged. Rebuild the separate plugin from the lab:

```bash
source /opt/ros/lyrical/setup.bash
cmake -S gui_mission_view -B gui_mission_view/build
cmake --build gui_mission_view/build -j2
```

[Exact acceptance summary](results/live-full-mission-view/summary.json) · [Application guide](application-integration/overlay/docs/dashboard-simulation-controls.md) · [Reviewable application patch](application-integration/application.patch)

The final live scene is intentionally retained for inspection; use Close Gazebo view before starting a new mission. Next useful extension: search several assigned areas before returning home, using the same frozen controller as the baseline.

![Completed full mission in Gazebo](results/live-full-mission-view/outage/completed.png)

![Earlier live doorway view](results/live-full-mission-view/doorway/live.png)
''');print(json.dumps({k:v for k,v in summary.items() if k!='viewer_sha256'},indent=2))
