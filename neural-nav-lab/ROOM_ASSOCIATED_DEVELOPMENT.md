# Association and full 3D escape follow-up — 3 December 2026

**Development only: not qualified and not promoted.** No PPO training or weight changes. The selected validated application profile remains preserved.

## Changes

A captured v8 forecast associated an actual occupant’s novel returns with adjacent fixed clutter because the overlap padding was 0.50 m. The follow-up uses 0.15 m padding around measured track boxes. Normal static hit-point clearance and unassociated raw-return hazards remain active. Simulator truth was used only to label the offline postmortem, never as input to deployed association.

The independent guard and separate planning preview now also test vertical and 45-degree diagonal commands. The old standard pool had 27 entries; the new pool has 81 before any duplicates, with the same speed cap, geometry, dynamics and 0.65 m hard certificate. When every command is uncertified, a non-worsening minimum with improved terminal clearance can beat a zero-command tie; such a command remains explicitly uncertified. Unit tests cover CPU/native acceleration bounds and prevent vertical motion from bypassing measured occupant columns.

## Actual development missions

| Run | Version | Backend | Rooms | Returned | Contact | All gates | Uncertified steps |
|---|---|---|---:|---|---|---|---:|
| collision-replay-1 | association plus 3D escapes | cpu | 2 | False | False | False | 97 |
| development-1 | association only | cpu | 2 | True | False | False | 7 |
| development-2 | association only | cpu | 2 | True | False | False | 4 |
| development-3 | association plus 3D escapes | cpu | 2 | False | False | False | 266 |
| native-development-1 | association only | native | 2 | False | False | False | 69 |

Each snapshot and mission identity records its actual source version. The collision replay uses an already-failed v8 scene and is not fresh validation. No v8 outcome or seed was replaced. These development missions still fail full mission gates, so a new qualification cohort was not started for this follow-up.

## Native vertical disturbance regressions

These intentionally begin outside the modeled 0.65 m margin, with a vertical disturbance request, then request zero velocity under the independent guard. They test physical escape, not full command certification or mission completion.

| Case | Initial body clearance | Minimum body clearance | Away displacement | Contact | Physical escape |
|---|---:|---:|---:|---|---|
| ceiling | 0.361 m | 0.355 m | 0.399 m | False | True |
| floor | 0.226 m | 0.220 m | 0.587 m | False | True |

The initial outside-margin state produces explicitly uncertified bounds; these tests do not turn those commands into qualified operation. Minimum actual body clearance stayed above the unchanged 0.20 m physical gate.

## Reproduce

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/room_associated_mission.py --seed 34010000001 --output NEW_DIRECTORY
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH" GZ_PARTITION=echorescue_new_vertical_test
.venv/bin/python scripts/associated_vertical_regression.py --output NEW_NATIVE_DIRECTORY
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_associated.py
```

Snapshots and exact hashes are in `experiments/room_associated_development_1` and each development result folder. Recorded directories cannot silently accept changed identities. No paid services were used.

Next: establish safe, time-dependent crossing/backup trajectories that keep future tracking transitions inside the certified region. Matching forecasts, correcting association and adding vertical authority do not yet solve that mission-planning problem.
