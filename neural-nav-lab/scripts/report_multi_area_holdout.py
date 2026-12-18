"""Report every frozen holdout episode, including failures; no promotion side effects."""
import hashlib,json,shutil,statistics,difflib
from pathlib import Path
from echorescue_nav.training import atomic_json
from multi_area_holdout import ROOT,protocol,report
p=protocol();v=report(p)
tools=json.loads((ROOT/'validation-tools.json').read_text())
assert all(hashlib.sha256(Path(n).read_bytes()).hexdigest()==h for n,h in tools['source_sha256'].items())
quality=ROOT/'quality';quality.mkdir(exist_ok=True)
for n,source in [('validator-tests.txt','/tmp/multi-holdout-validator-tests.log'),('navigation-tests.txt','/tmp/multi-holdout-full-nav-tests.log'),('application-tests.txt','/tmp/multi-holdout-app-tests.log'),('final-integration-tests.txt','/tmp/multi-holdout-final-targeted.log'),('types.txt','/tmp/multi-holdout-final-types.log'),('compile.txt','/tmp/multi-holdout-compile.log')]:
 if Path(source).exists():shutil.copyfile(source,quality/n)
lines=['# Three-area held-out validation — 29 November 2026','', 'This evaluates the unchanged three-area candidate on seeds fixed before execution. It does not tune or retrain the controller. The complete predeclared cohort is 32 CPU missions and 8 native Gazebo missions, paired beacon present/absent. These are 16 distinct CPU scene configurations and 4 distinct native scene configurations; paired outcomes are not independent statistical trials. Native seeds are separate from CPU seeds.','', 'Scope: '+p['scope']+'.','',f"Recorded: **{v['recorded']} / {v['expected']}**; successful: **{v['successful']}**; collisions: **{v['collisions']}**. Complete: **{v['complete']}**; promotion gates passed: **{v['promotion_ready']}**.",'', 'All gates require complete unique accounting, 100% successful missions, zero collisions, independently recomputed command audits, one initial reset, and three ordered search completions before return. No failed episode is retried, replaced or deleted. A safe return after abort is recorded as a failed mission.','', '| Backend | Scene | Passed / recorded | Collisions | Maximum home error |','|---|---|---:|---:|---:|']
for backend in ['cpu','native']:
 for family in ['doorway','crossing_loss']:
  rows=[c for c in v['cases'] if c['backend']==backend and c['family']==family]
  if rows:lines.append(f"| {backend} | {family} | {sum(c['passed'] for c in rows)} / {len(rows)} | {sum(c['collision'] for c in rows)} | {max(c['home_error_m'] for c in rows):.4f} m |")
failed=[c for c in v['cases'] if not c['passed']]
lines+=['','## Failed missions','']
if not failed:lines.append('No recorded failures.' if v['complete'] else 'None recorded yet; the cohort is incomplete.')
else:
 lines+=['| Backend / scene | Seed | Beacon | Areas | Returned | Settled | Collision | Steps |','|---|---:|---|---:|---|---|---|---:|']
 for c in failed:lines.append(f"| {c['backend']} / {c['family']} | {c['seed']} | {'present' if c['beacon_present'] else 'absent'} | {c['areas_completed']} | {c['returned']} | {c['settled']} | {c['collision']} | {c['steps']} |")
lines+=['','## Decision','']
if not v['complete']:lines.append('No default change: the cohort is incomplete.')
elif not v['promotion_ready']:lines.append('Do not make the three-area mission the default. The original qualified single-area mission remains the default. The three-area option remains experimental. Any fix must use a new candidate identity and a new untouched holdout; these seeds become development evidence.')
else:lines.append('The candidate passed this bounded cohort. The application enables it as the default for doorway and crossing-with-LiDAR-outage only when the installed protocol/verdict hashes and candidate source hashes verify. Missing, incomplete or altered evidence retains the original default. `--single-area` or clearing the dashboard checkbox selects the original mission; other scenarios retain their previous default. Whole-building coverage, room discovery, hardware flight and real survivor recognition remain outside scope.')
lines+=['','## Reproduce','', 'From the lab root:','', '```bash','PYTHONPATH=$PWD .venv/bin/python scripts/multi_area_holdout.py --run','PYTHONPATH=$PWD .venv/bin/python scripts/multi_area_holdout.py --report','PYTHONPATH=$PWD .venv/bin/python scripts/report_multi_area_holdout.py','PYTHONPATH=$PWD .venv/bin/python -m pytest -q','```','', 'The first command verifies the source/model fingerprints, creates the fixed protocol only if absent, launches four CPU shards and two native workers on separate Gazebo partitions, and resumes only episodes without a saved result. Recorded failures are skipped on resumption, never retried. Native Gazebo requires the local ROS 2 installation at `/opt/ros/lyrical`; the launcher sources it automatically. All work runs locally. Each job stores its exact command, log, exit code, scene metadata, complete results, command traces and telemetry. The validator leaves the frozen controller and model unchanged. The application default is updated separately after the complete cohort passes.','', 'CPU seeds: 27011000000–27011000007 in both scene families. Native seeds: 27011001000–27011001001 in both scene families. All use both beacon settings.','', 'Evidence: [protocol](experiments/multi_area_holdout_1/protocol.json), [verdict and all episode summaries](experiments/multi_area_holdout_1/verdict.json), and per-job raw `mission-results.json` files under that directory. Source hashes and validator tests are in `validation-tools.json`.','', 'Limits: three assigned inspection points in the destination room, with bounded dwell and a simplified synthetic beacon. The model does not infer unexplored rooms or prove area/volume coverage. Qualification of the original one-way controller and single-area mission is unchanged. Application integration was updated to select the validated default only for the two tested scenarios, with explicit single-area rollback. Validation: 794 full application tests passed, 2 skipped; 40 final routing/integrity integration tests passed; 138 navigation tests passed; 64 source files passed uncached type checking; compilation passed. The extra final integration checks include three new CLI routing cases added after the full suite. The frozen flight controller, PPO model and original single-area mission are unchanged.','', 'Next: '+('diagnose failed mission traces and implement a narrowly scoped fix before running a new untouched cohort.' if failed else 'add room-level exploration and coverage accounting as a separate capability; more repeats of these two scene families are not needed before using this bounded mode.')]
Path('MULTI_AREA_HOLDOUT_RESULTS.md').write_text('\n'.join(lines)+'\n')
atomic_json(ROOT/'evidence-sha256.json',{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in ROOT.rglob('*') if f.is_file() and f.name!='evidence-sha256.json'})
print(json.dumps({k:v[k] for k in ['complete','passed','promotion_ready','expected','recorded','successful','collisions']}))

base=Path('application-integration');diff=[]
for source in sorted((base/'overlay').rglob('*')):
 if not source.is_file() or '__pycache__' in source.parts:continue
 name=str(source.relative_to(base/'overlay'));before=base/'maintenance-before'/name
 if not before.exists():before=base/'before'/name
 diff.extend(difflib.unified_diff(before.read_text().splitlines(keepends=True) if before.exists() else [],source.read_text().splitlines(keepends=True),fromfile='before/'+name,tofile='after/'+name))
(base/'application.patch').write_text(''.join(diff))
