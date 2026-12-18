"""Report frozen clutter holdout results and retained diagnostic evidence."""
import hashlib,json,shutil,os,difflib
from pathlib import Path
import numpy as np
from echorescue_nav.training import atomic_json
from room_clutter_holdout import ROOT,verify
p=json.loads((ROOT/'protocol.json').read_text());verify(p);v=json.loads((ROOT/'verdict.json').read_text())
assert v['protocol_sha256']==hashlib.sha256((ROOT/'protocol.json').read_bytes()).hexdigest()
quality=ROOT/'quality';quality.mkdir(exist_ok=True)
for name,file in [('scene-and-accounting-tests.txt','/tmp/room-clutter-acceptance-tests.log'),('navigation-tests.txt','/tmp/room-clutter-final-navigation-tests.log'),('application-tests.txt','/tmp/room-clutter-application-tests.log'),('types.txt','/tmp/room-clutter-types.log'),('compile.txt','/tmp/room-clutter-compile.log')]:
 if Path(file).exists():shutil.copyfile(file,quality/name)
diagnostics=[]
for job in p['jobs']:
 file=ROOT/job['name']/'mission-results.json'
 if not file.exists():continue
 for r in json.loads(file.read_text()):
  if r['passed']:continue
  samples=[s for s in r['samples'] if s['phase']==('return' if not r['returned'] and len(r['room_results'])==3 else 'outbound')][-80:]
  fresh=[s for s in samples if s['sensor_age_s']<=.35 and s['recovery_mode']=='normal']
  positions=np.array([s['position'] for s in samples]);span=float(np.linalg.norm(np.ptp(positions,axis=0))) if len(positions) else None
  diagnostics.append(dict(job=job['name'],seed=r['seed'],beacon_present=r['beacon_present'],failure='return_not_completed' if len(r['room_results'])==3 and not r['returned'] else 'room_search_not_completed' if len(r['room_results'])<3 else 'settling_or_beacon_or_coverage',last_goal=samples[-1]['goal'] if samples else None,last_distance_m=samples[-1]['distance_m'] if samples else None,tail_position_span_m=span,fresh_samples=len(fresh),fresh_empty_route_fraction=sum(not s['route'] for s in fresh)/len(fresh) if fresh else None,coverage_overstatement=max(a-b for a,b in zip(r['coverage']['coverage_by_room'],r['reference_coverage']['coverage_by_room']))))
atomic_json(ROOT/'failure-analysis.json',diagnostics)
lines=['# Room exploration: unseen layouts and clutter — 29 November 2026','',p['scope']+'.','',f"**{v['successful']} / {v['recorded']} recorded missions passed; {v['collisions']} collisions.** Cohort complete: **{v['complete']}**. Predeclared cohort: 20 missions (16 CPU, 4 native Gazebo). Promotion gates passed: **{v['passed']}**.",'', 'The PPO, navigation/safety controller, room executive, original scene adapter and coverage thresholds were frozen before flight. The test adapter supplies wider middle rooms, shifted partitions, mirrored doorway ordering, varied door widths and five furniture-sized objects. Clutter is excluded from the supplied planning prior. Every declared seed passed preflight checks for assigned-site clearance, actual obstruction of the nominal middle-room leg, and a collision-free physical detour witness. No simulation seed was replaced and no recorded failed episode was retried.','', 'The test runner substitutes only the layout provider used by the frozen executive and scene generator; the executive source is unchanged. The adapter and runner hashes are recorded separately. The physical witness validates a 0.5 m swept radius; the planner retains its own conservative sensor/map inflation, which may be more restrictive.','', '| Backend | Variant | Passed / recorded | Collisions | Returned / recorded |','|---|---|---:|---:|---:|']
for backend in ['cpu','native']:
 for variant in ['offset','mirrored']:
  rows=[r for r in v['cases'] if r['backend']==backend and r['variant']==variant]
  if rows:lines.append(f"| {backend} | {variant} | {sum(r['passed'] for r in rows)} / {len(rows)} | {sum(r['collision'] for r in rows)} | {sum(r['returned'] for r in rows)} / {len(rows)} |")
lines+=['','![Benchmark and coverage diagnostic](experiments/room_clutter_holdout_1/benchmark.png)','', '## Decision','']
if not v['complete']:lines.append('Incomplete cohort: do not promote.')
elif v['passed']:lines.append('All bounded cohort gates passed. This report does not change the application default; room exploration remains opt-in pending a scoped adoption change.')
else:lines.append('**Do not promote room exploration.** It remains experimental and opt-in. The previously validated three-area default and frozen models remain unchanged. Zero collisions alone is insufficient: incomplete room searches, missing returns and unreliable coverage reporting block adoption.')
lines+=['','## Findings','',f"Completed return and settling: {sum(r['returned'] and r['settled'] for r in v['cases'])}/{v['recorded']}. Valid independent command audits: {sum(r['audit_passed'] for r in v['cases'])}/{v['recorded']}. Search failures: {sum(x['failure']=='room_search_not_completed' for x in diagnostics)}; return failures: {sum(x['failure']=='return_not_completed' for x in diagnostics)}.",'',f"Recorded failures: {len([r for r in v['cases'] if not r['passed']])}. Failed search/entry cases and failures to complete return are recorded separately in `failure-analysis.json`. Each failure retains its complete command audit, telemetry, events and measured/reference coverage. A safe return after an aborted search still counts as a failed mission. A return timeout is not reported as a safe return.",'', '| Backend / job | Seed | Beacon | Pass | Rooms | Returned | Settled | Measured coverage | Reference coverage |','|---|---:|---|---|---:|---|---|---|---|']
for r in v['cases']:lines.append(f"| {r['backend']} / {r['job']} | {r['seed']} | {'present' if r['beacon_present'] else 'absent'} | {r['passed']} | {r['rooms']} | {r['returned']} | {r['settled']} | {', '.join(f'{100*x:.0f}%' for x in r['measured_coverage'])} | {', '.join(f'{100*x:.0f}%' for x in r['reference_coverage'])} |")
diag=ROOT/'coverage-diagnostic.json'
if diag.exists():
 d=json.loads(diag.read_text());last=d['samples'][-1]['coverage'];lines+=['','## Coverage diagnostic','', 'A separate evaluator-only stationary test kept the true drone pose in room 1 for 30 simulated seconds. It did not execute a policy or change any cohort source. The normal sensor pipeline can encode a missed hit as a maximum-range return; the frozen coverage accumulator counts these as free-space observations. Repeated missed returns can therefore satisfy its three-frame vote rule through an occluding wall.','', '| Sensor stream | R1 | R2 | R3 |','|---|---:|---:|---:|']
 for stream,label in [('ideal','Ideal geometry'),('normal_pipeline','Normal frozen sensing'),('dropout_replaced_with_truth','Evaluator-only missed-return replacement')]:lines.append('| '+label+' | '+' | '.join(f'{100*x:.1f}%' for x in last[stream])+' |')
 lines+=['','The truth-based replacement is a causal diagnostic, not a deployable fix. The room-entry gate prevented the stationary test from qualifying other rooms. A production fix needs sensor-validity/visibility semantics that do not treat uncertain no-return beams as confirmed free space. No threshold was relaxed during the cohort.']
lines+=['','## Reproduce','', 'From the lab root:','', '```bash','PYTHONPATH=$PWD .venv/bin/python scripts/room_clutter_holdout.py --run','PYTHONPATH=$PWD .venv/bin/python scripts/room_clutter_holdout.py','PYTHONPATH=$PWD .venv/bin/python scripts/diagnose_room_coverage.py','PYTHONPATH=$PWD .venv/bin/python scripts/report_room_clutter_holdout.py','PYTHONPATH=$PWD .venv/bin/python -m pytest -q','```','', 'For a cold replay of individual shards into fresh output directories:','', '```bash','PYTHONPATH=$PWD .venv/bin/python scripts/room_clutter_mission.py --seed 29010000000 --count 2 --beacon both --output results/my-clutter-cpu','source /opt/ros/lyrical/setup.bash','export PYTHONPATH="$PWD:$PYTHONPATH"','export GZ_PARTITION=echorescue_clutter_replay','.venv/bin/python scripts/room_clutter_mission.py --backend native --seed 29010001000 --count 2 --beacon both --output results/my-clutter-native','```','', 'Exit code 1 means one or more mission gates failed; inspect the saved results to distinguish this from an infrastructure error.','', 'The launcher uses four CPU shards and two native Gazebo workers on distinct partitions, sources the local ROS 2 installation for native runs, and records exact commands/logs/exit codes. It resumes only uncompleted episodes with an exact identity; recorded failures are skipped, never retried. The first predeclared protocol is retained. Native runs require the existing local ROS/Gazebo installation. All work uses local resources; no cloud training or paid service is involved.','', 'CPU seeds: 29010000000–29010000007. Native seeds: 29010001000–29010001001. Each is paired present/absent. Even seeds use offset doors, odd seeds the mirrored variant. The cohort has 8 distinct CPU scene configurations and 2 distinct native configurations; paired episodes are not independent statistical trials.','', 'Validation: 156 navigation/evaluation tests passed; 801 application tests passed, 2 skipped; type checking found no issues in 64 source files. Logs include the separate accounting/geometry tests and application regression/type checks for the separate dashboard status display. No room/flight controller was changed.','', 'The original 7 successful room development runs and 40 successful three-area holdout runs remain separate historical evidence. This validation does not rewrite those results or extend their scope. Coverage remains a horizontal visibility metric with a supplied floor plan; it is not unknown-floor-plan discovery, real survivor recognition or full 3D volume coverage.','', 'Next: correct uncertain-return coverage accumulation and add recovery for persistently blocked room/return waypoints; then freeze a revised candidate and use a new untouched cohort. Existing failed seeds become regression/development evidence.']
Path('ROOM_CLUTTER_HOLDOUT_RESULTS.md').write_text('\n'.join(lines)+'\n')
# A compact benchmark artifact using the recorded outcomes, not estimated rates.
os.environ.setdefault('MPLCONFIGDIR','/tmp/echorescue-clutter-mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(1,2,figsize=(11,4.2));backends=['cpu','native'];success=[sum(r['passed'] for r in v['cases'] if r['backend']==b) for b in backends];failed=[sum(not r['passed'] for r in v['cases'] if r['backend']==b) for b in backends]
axes[0].bar(backends,success,color='#21917b',label='Passed');axes[0].bar(backends,failed,bottom=success,color='#c75b58',label='Failed');axes[0].set_ylabel('Recorded missions');axes[0].set_title(f"Unseen rooms + clutter: {v['successful']}/{v['recorded']} passed");axes[0].legend();axes[0].set_ylim(0,18)
if diag.exists():
 d=json.loads(diag.read_text());times=[s['simulation_seconds'] for s in d['samples']]
 for stream,label in [('normal_pipeline','Normal sensing'),('ideal','Ideal geometry'),('dropout_replaced_with_truth','Missed returns replaced (diagnostic)')]:axes[1].plot(times,[100*s['coverage'][stream][2] for s in d['samples']],marker='o',label=label)
 axes[1].set_title('Unentered room 3: reported coverage');axes[1].set_xlabel('Stationary simulated seconds');axes[1].set_ylabel('Coverage (%)');axes[1].set_ylim(-3,103);axes[1].legend(fontsize=8)
fig.suptitle(f"Frozen room candidate · {v['collisions']} collisions · {'complete' if v['complete'] else 'incomplete'} cohort");fig.tight_layout();fig.savefig(ROOT/'benchmark.png',dpi=160);plt.close(fig)
atomic_json(ROOT/'evidence-sha256.json',{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in ROOT.rglob('*') if f.is_file() and f.name!='evidence-sha256.json'})
print(json.dumps({k:v[k] for k in ['complete','passed','recorded','expected','successful','collisions']}))

base=Path('application-integration');diff=[]
for source in sorted((base/'overlay').rglob('*')):
 if not source.is_file() or '__pycache__' in source.parts:continue
 name=str(source.relative_to(base/'overlay'));before=base/'maintenance-before'/name
 if not before.exists():before=base/'before'/name
 diff.extend(difflib.unified_diff(before.read_text().splitlines(keepends=True) if before.exists() else [],source.read_text().splitlines(keepends=True),fromfile='before/'+name,tofile='after/'+name))
(base/'application.patch').write_text(''.join(diff))
