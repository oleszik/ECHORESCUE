# Room exploration: unseen layouts and clutter — 29 November 2026

Frozen floor-plan-assisted room executive on wider middle rooms, mirrored offset doors and five unseen furniture obstacles.

**2 / 20 recorded missions passed; 0 collisions.** Cohort complete: **True**. Predeclared cohort: 20 missions (16 CPU, 4 native Gazebo). Promotion gates passed: **False**.

The PPO, navigation/safety controller, room executive, original scene adapter and coverage thresholds were frozen before flight. The test adapter supplies wider middle rooms, shifted partitions, mirrored doorway ordering, varied door widths and five furniture-sized objects. Clutter is excluded from the supplied planning prior. Every declared seed passed preflight checks for assigned-site clearance, actual obstruction of the nominal middle-room leg, and a collision-free physical detour witness. No simulation seed was replaced and no recorded failed episode was retried.

The test runner substitutes only the layout provider used by the frozen executive and scene generator; the executive source is unchanged. The adapter and runner hashes are recorded separately. The physical witness validates a 0.5 m swept radius; the planner retains its own conservative sensor/map inflation, which may be more restrictive.

| Backend | Variant | Passed / recorded | Collisions | Returned / recorded |
|---|---|---:|---:|---:|
| cpu | offset | 2 / 8 | 0 | 4 / 8 |
| cpu | mirrored | 0 / 8 | 0 | 4 / 8 |
| native | offset | 0 / 2 | 0 | 2 / 2 |
| native | mirrored | 0 / 2 | 0 | 2 / 2 |

![Benchmark and coverage diagnostic](experiments/room_clutter_holdout_1/benchmark.png)

## Decision

**Do not promote room exploration.** It remains experimental and opt-in. The previously validated three-area default and frozen models remain unchanged. Zero collisions alone is insufficient: incomplete room searches, missing returns and unreliable coverage reporting block adoption.

## Findings

Completed return and settling: 12/20. Valid independent command audits: 20/20. Search failures: 10; return failures: 8.

Recorded failures: 18. Failed search/entry cases and failures to complete return are recorded separately in `failure-analysis.json`. Each failure retains its complete command audit, telemetry, events and measured/reference coverage. A safe return after an aborted search still counts as a failed mission. A return timeout is not reported as a safe return.

| Backend / job | Seed | Beacon | Pass | Rooms | Returned | Settled | Measured coverage | Reference coverage |
|---|---:|---|---|---:|---|---|---|---|
| cpu / cpu-0 | 29010000000 | present | False | 3 | False | False | 100%, 100%, 100% | 100%, 100%, 100% |
| cpu / cpu-0 | 29010000000 | absent | False | 3 | False | False | 100%, 100%, 100% | 100%, 100%, 100% |
| cpu / cpu-0 | 29010000001 | present | False | 1 | True | True | 100%, 100%, 100% | 100%, 100%, 36% |
| cpu / cpu-0 | 29010000001 | absent | False | 1 | True | True | 100%, 100%, 100% | 100%, 100%, 36% |
| cpu / cpu-1 | 29010000002 | present | True | 3 | True | True | 100%, 100%, 100% | 100%, 100%, 100% |
| cpu / cpu-1 | 29010000002 | absent | True | 3 | True | True | 100%, 100%, 100% | 100%, 100%, 100% |
| cpu / cpu-1 | 29010000003 | present | False | 1 | True | True | 100%, 100%, 100% | 100%, 100%, 41% |
| cpu / cpu-1 | 29010000003 | absent | False | 1 | True | True | 100%, 100%, 100% | 100%, 100%, 41% |
| cpu / cpu-2 | 29010000004 | present | False | 3 | False | False | 100%, 100%, 100% | 100%, 100%, 100% |
| cpu / cpu-2 | 29010000004 | absent | False | 3 | False | False | 100%, 100%, 100% | 100%, 100%, 100% |
| cpu / cpu-2 | 29010000005 | present | False | 3 | False | False | 100%, 100%, 100% | 99%, 100%, 97% |
| cpu / cpu-2 | 29010000005 | absent | False | 3 | False | False | 100%, 100%, 100% | 99%, 100%, 97% |
| cpu / cpu-3 | 29010000006 | present | False | 1 | True | True | 100%, 100%, 100% | 100%, 87%, 34% |
| cpu / cpu-3 | 29010000006 | absent | False | 1 | True | True | 100%, 100%, 100% | 100%, 87%, 34% |
| cpu / cpu-3 | 29010000007 | present | False | 3 | False | False | 100%, 100%, 100% | 100%, 100%, 99% |
| cpu / cpu-3 | 29010000007 | absent | False | 3 | False | False | 100%, 100%, 100% | 100%, 100%, 99% |
| native / native-0 | 29010001000 | present | False | 2 | True | True | 100%, 100%, 100% | 100%, 100%, 39% |
| native / native-0 | 29010001000 | absent | False | 1 | True | True | 100%, 100%, 100% | 100%, 100%, 38% |
| native / native-1 | 29010001001 | present | False | 2 | True | True | 100%, 100%, 100% | 100%, 100%, 39% |
| native / native-1 | 29010001001 | absent | False | 1 | True | True | 100%, 100%, 100% | 100%, 100%, 38% |

## Coverage diagnostic

A separate evaluator-only stationary test kept the true drone pose in room 1 for 30 simulated seconds. It did not execute a policy or change any cohort source. The normal sensor pipeline can encode a missed hit as a maximum-range return; the frozen coverage accumulator counts these as free-space observations. Repeated missed returns can therefore satisfy its three-frame vote rule through an occluding wall.

| Sensor stream | R1 | R2 | R3 |
|---|---:|---:|---:|
| Ideal geometry | 92.6% | 31.6% | 0.0% |
| Normal frozen sensing | 100.0% | 95.5% | 63.2% |
| Evaluator-only missed-return replacement | 94.7% | 33.1% | 0.0% |

The truth-based replacement is a causal diagnostic, not a deployable fix. The room-entry gate prevented the stationary test from qualifying other rooms. A production fix needs sensor-validity/visibility semantics that do not treat uncertain no-return beams as confirmed free space. No threshold was relaxed during the cohort.

## Reproduce

From the lab root:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_clutter_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/room_clutter_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/diagnose_room_coverage.py
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_clutter_holdout.py
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
```

For a cold replay of individual shards into fresh output directories:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_clutter_mission.py --seed 29010000000 --count 2 --beacon both --output results/my-clutter-cpu
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_clutter_replay
.venv/bin/python scripts/room_clutter_mission.py --backend native --seed 29010001000 --count 2 --beacon both --output results/my-clutter-native
```

Exit code 1 means one or more mission gates failed; inspect the saved results to distinguish this from an infrastructure error.

The launcher uses four CPU shards and two native Gazebo workers on distinct partitions, sources the local ROS 2 installation for native runs, and records exact commands/logs/exit codes. It resumes only uncompleted episodes with an exact identity; recorded failures are skipped, never retried. The first predeclared protocol is retained. Native runs require the existing local ROS/Gazebo installation. All work uses local resources; no cloud training or paid service is involved.

CPU seeds: 29010000000–29010000007. Native seeds: 29010001000–29010001001. Each is paired present/absent. Even seeds use offset doors, odd seeds the mirrored variant. The cohort has 8 distinct CPU scene configurations and 2 distinct native configurations; paired episodes are not independent statistical trials.

Validation: 156 navigation/evaluation tests passed; 801 application tests passed, 2 skipped; type checking found no issues in 64 source files. Logs include the separate accounting/geometry tests and application regression/type checks for the separate dashboard status display. No room/flight controller was changed.

The original 7 successful room development runs and 40 successful three-area holdout runs remain separate historical evidence. This validation does not rewrite those results or extend their scope. Coverage remains a horizontal visibility metric with a supplied floor plan; it is not unknown-floor-plan discovery, real survivor recognition or full 3D volume coverage.

Next: correct uncertain-return coverage accumulation and add recovery for persistently blocked room/return waypoints; then freeze a revised candidate and use a new untouched cohort. Existing failed seeds become regression/development evidence.
