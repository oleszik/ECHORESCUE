# Revised room coverage and recovery — 29 November 2026

Fresh frozen evaluation: **20/20 missions passed**, 0 observed collisions. Cohort complete: True. Independent trace recheck: 20/20 passed.

Worst fresh-cohort actual body clearance: **0.539 m** (gate 0.20 m). Maximum coverage overstatement at any evaluated time: **5.3 percentage points** (gate 10). Maximum final home error: **0.187 m** (unchanged gate 0.65 m).

## What changed

Uncertain maximum-range/no-return beams no longer add free-space votes, either to coverage or to the revised navigation map. Finite trusted returns bound each free ray before its surface hit. Coverage remains historical and monotonic; a development attempt to accumulate permanent surface vetoes over-counted noise and was removed. The stationary diagnostic uses exactly the same sensor stream as before: fictitious room-3 coverage after 30 s fell from 63.2% to 0%, matching the evaluator’s 0%. No simulator truth is used by the production coverage fix.

The planner now searches the existing measured arrival region when the nominal goal voxel is blocked: an alternative planned endpoint must remain within 0.40 m of the unchanged mission goal, inside its original 0.45 m arrival tolerance. Occupancy/clearance parameters are not reduced. A measured no-progress detector can choose a later predefined inspection vantage or portal stage; it never counts that as a completed room. Rooms still require actual entry, search dwell and 85% measured coverage. Return follows recorded estimated outbound positions, rather than fixed portal chords; any recovery shortcut requires an observed free segment. Map, sensor clocks and plant continue throughout, with exactly one initial reset.

The original traffic-oriented safety profile still stalled in some furnished-room development cases. This revised candidate therefore uses a **separate static-room-only independent guard**. It consumes registered LiDAR points and velocity, retains recent static returns, predicts 1.8 seconds ahead, and applies nominal 0.75 m clearance with a 0.65 m hard moving-command floor. Freshness, speed caps, three-frame reacquisition and gradual release remain enforced. Uncertain or stale LiDAR causes a hold; the acoustic sensor is retained but does not authorize blind route progress in this static profile. The guard receives no goals, map, simulator boxes or witness path. The original qualified MissionShield, PPO weights and moving-traffic default remain unchanged.

This is a new safety profile with static-scene assumptions, not an inheritance of the original moving-actor qualification. Every moving-command certificate is rechecked from raw trace clearances, and actual body clearance is independently measured against simulation geometry using the existing 0.22 m collision radius. The geometric evaluator uses time-aligned true scan poses; truth stays in the evaluator and never enters steering.

## Frozen fresh-seed cohort

The candidate and harness were fingerprinted before execution. CPU seeds 30010000000–30010000007 and native seeds 30010001000–30010001001 were untouched during development. Each was paired beacon present/absent: 16 CPU and 4 native missions, comprising 8 distinct CPU and 2 distinct native configurations. Paired episodes are not independent statistical trials. The same clutter/layout distribution includes shifted walls, mirrored doors and five obstacles that obstruct the nominal route. All assigned-site and physical-detour checks pass before flight.

| Backend | Variant | Passed / total | Minimum body clearance | Max coverage overstatement |
|---|---|---:|---:|---:|
| cpu | offset | 8 / 8 | 0.556 m | 5.3 pp |
| cpu | mirrored | 8 / 8 | 0.544 m | 5.3 pp |
| native | offset | 2 / 2 | 0.539 m | 3.9 pp |
| native | mirrored | 2 / 2 | 0.556 m | 3.9 pp |

All predeclared gates require completion of every unique episode, zero collisions, one reset, three ordered room completions before return, valid modality/speed audits, valid static moving-command clearance certificates, at least 0.20 m actual body clearance and at most 10 percentage points of coverage overstatement. The original 85% measured / 80% evaluator coverage and return/settling limits are retained. No failed episode was retried or seed replaced.

The earlier frozen room candidate scored 2/20 on its original clutter cohort. Those results and failed development candidates remain preserved. The fresh revised cohort uses different seeds, so this comparison is not a paired statistical experiment. Several old failing scenes also passed during development; they were not counted as fresh evidence.

![Fresh evaluation and coverage diagnostic](experiments/room_recovery_holdout_1/benchmark.png)

## Additional regression and visible runs

| Run | Seed | Beacon | Pass | Collisions | Minimum body clearance | Home error |
|---|---:|---|---|---:|---:|---:|
| final-clear-regression | 28010000000 | present | True | 0 | 0.892 m | 0.110 m |
| final-clear-regression | 28010000000 | absent | True | 0 | 0.892 m | 0.110 m |
| dashboard-static | 25000000000 | present | True | 0 | 0.567 m | 0.046 m |

Software validation: 181 navigation/evaluation tests passed; 805 application tests passed, 2 skipped; type checking is clean across 64 application source files. Independent guard tests cover collision veto, emergency retreat, unknown/stale sensing, reacquisition, invalid state and explicit static scope. Acceptance tests reject false coverage, inadequate physical clearance, missing certificates, duplicate and incomplete episodes. Raw quality logs are included with the evidence.

## Reproduce

From the lab root:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_recovery_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/room_recovery_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/diagnose_room_recovery_coverage.py
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_recovery.py
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
```

The fixed harness resumes only episodes without a recorded result and requires exact source/model identities. Saved failures are never retried. For cold replay into a fresh directory:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_recovery_mission.py --seed 30010000000 --count 2 --beacon both --output results/my-recovery-cpu
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_recovery_replay
.venv/bin/python scripts/room_recovery_mission.py --seed 30010001000 --count 2 --beacon both --backend native --output results/my-recovery-native
```

From the application root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --room-recovery --family clutter --backend native --gazebo-window
```

Choose “Cluttered rooms · revised static recovery (experimental)” in the dashboard. It is separate from the original room option and the qualified three-area default. Native viewing remains read-only, with outer-wall cutaway and paused final inspection. Close Gazebo view to release the job. Use `--family clear` with the revised CLI flag for empty-room regression; only static clear/clutter scene families are supported.

## Limits and next step

This is supplied-floor-plan, three-room, horizontal LiDAR inspection with a synthetic beacon. It is not unknown-building discovery, full 3D search coverage or real survivor recognition. The new independent guard assumes static furniture; moving occupants require a different validated safety profile. It is available as a separate experimental option, while the previously qualified dynamic/default profile stays intact. All runs used local computing and software-rendered Gazebo. No paid cloud or new PPO training was used.

Next: extend and validate moving-occupant handling while preserving this static-furniture performance.
