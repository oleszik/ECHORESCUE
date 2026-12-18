"""Development-only association/3D fallback report; never claims fresh qualification."""
import hashlib,json
from pathlib import Path
from echorescue_nav.training import atomic_json
from echorescue_nav.room_associated_evaluation import assess

def main():
 root=Path('experiments/room_associated_development_1');root.mkdir(parents=True,exist_ok=True)
 parent=json.loads(Path('experiments/room_coherent_holdout_1/protocol.json').read_text());sources=dict(parent['source_sha256'])
 names=[str(p) for p in Path('echorescue_nav').glob('room_associated*.py')]+['scripts/room_associated_mission.py','scripts/associated_vertical_regression.py','scripts/report_room_associated.py']+[str(p) for p in Path('tests').glob('test_room_associated*.py')]
 for n in names:sources[n]=hashlib.sha256(Path(n).read_bytes()).hexdigest()
 identity=dict(source_sha256=sources,model_sha256=parent['model_sha256'],status='development_only_not_qualified',scope='No fresh qualification cohort for this follow-up; old failures retained; measured association margin 0.15m, full 3D guard candidates and non-worsening terminal-improvement best-effort escape; guard hard thresholds unchanged')
 if (root/'candidate.json').exists():assert json.loads((root/'candidate.json').read_text())==identity
 atomic_json(root/'candidate.json',identity)
 for n in sources:
  dest=root/'source_snapshot'/n;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(Path(n).read_bytes())
 cases=[];current_guard=sources['echorescue_nav/room_associated_safety.py']
 fields={'executive_sha256':'echorescue_nav/room_associated.py','runner_sha256':'scripts/room_associated_mission.py','safety_sha256':'echorescue_nav/room_associated_safety.py','navigation_sha256':'echorescue_nav/room_associated_navigation.py','forecast_sha256':'echorescue_nav/room_motion_forecast.py','parent_safety_sha256':'echorescue_nav/room_coherent_safety.py','parent_navigation_sha256':'echorescue_nav/room_coherent_navigation.py'}
 for folder in sorted(Path('results/room-associated').iterdir()):
  f=folder/'mission-results.json'
  if not f.exists():continue
  ident=json.loads((folder/'mission-identity.json').read_text());snapshot=folder/'source_snapshot'
  if not snapshot.exists():
   assert all(sources[n]==ident[k] for k,n in fields.items()),folder
   for n in sources:
    dest=snapshot/n;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(Path(n).read_bytes())
   atomic_json(folder/'source_sha256.json',sources)
  assert all(hashlib.sha256((snapshot/n).read_bytes()).hexdigest()==ident[k] for k,n in fields.items()),folder
  for r in json.loads(f.read_text()):
   checked=assess(r);cases.append(dict(run=folder.name,version='association plus 3D escapes' if ident['safety_sha256']==current_guard else 'association only',seed=r['seed'],backend=r['backend'],assessed_passed=checked['passed'],collision=r['collision'],rooms=len(r['room_results']),returned=r['returned'],minimum_body_clearance_m=r['min_body_clearance_m'],uncertified_steps=sum(not t['clearance_certificate'] for t in r['control_trace']),failed_gates=[k for k,v in checked['gates'].items() if not v]))
 vertical=json.loads(Path('results/room-associated/vertical-regression-1/results.json').read_text())
 summary=dict(status=identity['status'],fresh_qualification_performed=False,development_cases=cases,vertical_native_regressions=vertical,model_weights_changed=False,default_changed=False)
 atomic_json(root/'summary.json',summary)
 lines=['# Association and full 3D escape follow-up — 3 December 2026','','**Development only: not qualified and not promoted.** No PPO training or weight changes. The selected validated application profile remains preserved.','','## Changes','','A captured v8 forecast associated an actual occupant’s novel returns with adjacent fixed clutter because the overlap padding was 0.50 m. The follow-up uses 0.15 m padding around measured track boxes. Normal static hit-point clearance and unassociated raw-return hazards remain active. Simulator truth was used only to label the offline postmortem, never as input to deployed association.','','The independent guard and separate planning preview now also test vertical and 45-degree diagonal commands. The old standard pool had 27 entries; the new pool has 81 before any duplicates, with the same speed cap, geometry, dynamics and 0.65 m hard certificate. When every command is uncertified, a non-worsening minimum with improved terminal clearance can beat a zero-command tie; such a command remains explicitly uncertified. Unit tests cover CPU/native acceleration bounds and prevent vertical motion from bypassing measured occupant columns.','','## Actual development missions','','| Run | Version | Backend | Rooms | Returned | Contact | All gates | Uncertified steps |','|---|---|---|---:|---|---|---|---:|']
 for r in cases:lines.append(f'| {r["run"]} | {r["version"]} | {r["backend"]} | {r["rooms"]} | {r["returned"]} | {r["collision"]} | {r["assessed_passed"]} | {r["uncertified_steps"]} |')
 lines+=['','Each snapshot and mission identity records its actual source version. The collision replay uses an already-failed v8 scene and is not fresh validation. No v8 outcome or seed was replaced. These development missions still fail full mission gates, so a new qualification cohort was not started for this follow-up.','','## Native vertical disturbance regressions','','These intentionally begin outside the modeled 0.65 m margin, with a vertical disturbance request, then request zero velocity under the independent guard. They test physical escape, not full command certification or mission completion.','','| Case | Initial body clearance | Minimum body clearance | Away displacement | Contact | Physical escape |','|---|---:|---:|---:|---|---|']
 for r in vertical:lines.append(f'| {r["case"]} | {r["initial_body_clearance_m"]:.3f} m | {r["minimum_body_clearance_m"]:.3f} m | {r["away_displacement_m"]:.3f} m | {r["collision"]} | {r["physical_escape"]} |')
 lines+=['','The initial outside-margin state produces explicitly uncertified bounds; these tests do not turn those commands into qualified operation. Minimum actual body clearance stayed above the unchanged 0.20 m physical gate.','','## Reproduce','','```bash','PYTHONPATH=$PWD .venv/bin/python -m pytest -q','PYTHONPATH=$PWD .venv/bin/python scripts/room_associated_mission.py --seed 34010000001 --output NEW_DIRECTORY','source /opt/ros/lyrical/setup.bash','export PYTHONPATH="$PWD:$PYTHONPATH" GZ_PARTITION=echorescue_new_vertical_test','.venv/bin/python scripts/associated_vertical_regression.py --output NEW_NATIVE_DIRECTORY','PYTHONPATH=$PWD .venv/bin/python scripts/report_room_associated.py','```','','Snapshots and exact hashes are in `experiments/room_associated_development_1` and each development result folder. Recorded directories cannot silently accept changed identities. No paid services were used.','','Next: establish safe, time-dependent crossing/backup trajectories that keep future tracking transitions inside the certified region. Matching forecasts, correcting association and adding vertical authority do not yet solve that mission-planning problem.','']
 Path('ROOM_ASSOCIATED_DEVELOPMENT.md').write_text('\n'.join(lines));print(json.dumps(dict(development_cases=len(cases),qualified=sum(r['assessed_passed'] for r in cases),collisions=sum(r['collision'] for r in cases),vertical_physical_passes=sum(r['physical_escape'] for r in vertical))))
if __name__=='__main__':main()
