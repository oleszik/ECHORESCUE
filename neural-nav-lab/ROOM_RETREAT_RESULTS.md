# Anticipatory room retreat — 2 December 2026

**NOT QUALIFIED: 0/20 recorded missions passed; 0 observed collisions. Expected 20; complete: True.**

The qualified static-room option, original moving-traffic default, frozen PPO weights and previous failed 20-mission cohort are preserved. This is a separate experimental controller revision, not a retrained PPO model. It is not selected by the application default.

## Actual results

| Backend | Passed / recorded | Collisions | Returned | Three rooms |
|---|---:|---:|---:|---:|
| cpu | 0 / 16 | 0 | 12 | 2 |
| native | 0 / 4 | 0 | 4 | 1 |

Worst sampled actual body clearance: 0.337 m. Worst moving-body clearance: 0.337 m. Maximum horizontal coverage overstatement: 3.9 percentage points. Clearance uses the original 0.22 m collision radius. Continuous relative swept collision checks also run between samples.

Failed gates: reported_passed: 20, command_clearance: 20, coverage: 17, search: 17, mission_complete: 19, returned: 8.

![Frozen cohort comparison](experiments/room_retreat_holdout_1/benchmark.png)

The old v1 cohort passed 8/20 with 7 collisions; all seven collisions happened while hovering with fresh LiDAR. Its raw trace contained 1132 zero/moving commands marked certified despite a finite modeled bound below 0.65 m. The revised trace contains 0 such false certificates, 606 explicitly flagged infeasible commands and 0 explicitly unknown freshness holds. This accounting is stricter than v1. Collision counts refer to the unchanged independent physical evaluator. Small, paired present/absent cohorts on different seeds do not establish a statistical or hardware safety guarantee.

## What changed

The new independent guard (`room_retreat_safety.py`) detects sustained compact-object motion from measured LiDAR history: at least eight observations over 0.7 seconds, fitted speed above 0.12 m/s, and a linear-trend fit explaining at least 70% of measured position variance. This reduces changing-face centroid jitter. A strong confirmed trend may override a cached static-plane label. The guard receives no goal, route, simulator boxes, object identities, actor poses or scripted trajectory.

A 2.4-second look-ahead of the zero-command stopping position triggers retreat before the original 0.65 m moving/hover bound becomes infeasible. The issued-command rollout retains the original 1.8-second horizon, vehicle response and acceleration limits, nominal 0.75 m clearance and 0.65 m hard floor. Extending static-wall rollouts through room corners regressed navigation in development and was removed. Escape candidates prefer measured lateral clearance across the occupant travel direction, with short direction persistence; static measured walls and the geofence still veto candidates. The existing trusted-range 3D planner, floor-plan prior and measured-trail return are unchanged.

A zero command is no longer automatically certified. If every candidate violates the modeled bound, the guard may issue a measured best-effort improvement; that command is explicitly uncertified and rejects qualification even if no collision occurs. A finite violated bound cannot be hidden behind a freshness exception. Stale/unusable sensing still causes zero-command holding, three-frame reacquisition and gradual release; those holds carry unknown modeled clearance, not a false safety certificate. Actual collision, body clearance and full-mission gates apply throughout.

## Frozen protocol

The candidate, harness, tests, preserved v1 dependencies, scene generator and PPO were fingerprinted before this cohort. CPU seeds 32010000000–32010000007 and Gazebo seeds 32010001000–32010001001 were untouched in development; every scene is paired beacon present/absent (16 CPU + 4 native). Recorded failures are never retried, seeds are not replaced, and source/model hashes are checked throughout. Snapshot sources and scene metadata are included.

The same unchanged provider generates two continuously moving solid occupants and five clutter obstacles in offset/mirrored connected rooms. Occupant speeds are at most 0.408 m/s. Native bodies use Gazebo VelocityControl and actual odometry, not teleports; CPU collision checks use relative swept volumes. Truth is confined to simulation sensors and evaluator. No steering reads evaluator geometry.

Qualification requires every expected mission and all gates: zero collisions, one reset, three ordered rooms, >=85% measured and >=80% evaluator horizontal coverage, correct synthetic beacon result, stable return within 0.65 m, actual body/moving-body clearance >=0.20 m, coverage overstatement <=10 percentage points, >=10 close-encounter steps, >=0.5 m actual actor displacement and native path error <=0.15 m. Every issued command including hover must have a finite >=0.65 m modeled bound, except explicit zero-command unknown freshness/reacquisition holds. All raw traces are independently reassessed. Full 3D plant/LiDAR does not make horizontal coverage a full-volume or visual human search.

## Preserved development runs

| Directory | Episodes | Passed | Collisions | Minimum body clearance |
|---|---:|---:|---:|---:|
| development-1-collision-replay | 1 | 0 | 0 | 0.485 m |
| development-1-return-collision | 1 | 0 | 0 | 0.782 m |
| development-2-collision-replay | 1 | 0 | 0 | 0.718 m |
| development-3-collision-replay | 1 | 0 | 0 | 0.466 m |
| development-4-lateral-replay | 1 | 0 | 0 | 0.457 m |
| native-development-1 | 1 | 0 | 0 | 0.605 m |
| volume-probe-1 | 1 | 0 | 0 | 0.517 m |

Retained old collision seeds were used only for development. Early extended-horizon, motion-confirmation and escape-direction versions remain beside their results with source snapshots. They are not fresh evidence and do not replace failed v1 results.

## Software checks and preservation

The full 232-test navigation/evaluation suite passed, including 25 new retreat/acceptance tests. Two additional post-freeze lateral-escape/wall-veto checks passed; no candidate source was changed after freezing. They cover anticipatory motion before a hard-floor violation, invalid states, stale/reacquisition handling, rejection of a falsely certified zero command, bounded-vs-unknown accounting, and rejection of missing physical/mission evidence. Passing software tests is not qualification: the physical fresh-cohort verdict is authoritative. Three additional known-ceiling/geofence checks passed for the separate volume probe; they do not qualify that probe. Quality logs and the original-application preservation check are bundled.

## Reproduce

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/room_retreat_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/room_retreat_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_retreat.py
```

The fixed harness resumes missing episodes only with exact identities; a failed cohort returns nonzero. For cold replay use a fresh output directory:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_retreat_mission.py --seed 32010000000 --beacon both --output results/my-retreat-cpu
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_retreat_replay
.venv/bin/python scripts/room_retreat_mission.py --backend native --seed 32010001000 --beacon both --output results/my-retreat-native
```

Raw mission results, source snapshots, per-case gates, scene validation, logs and recursive evidence hashes live in `experiments/room_retreat_holdout_1`. Development results live in `results/room-retreat`.

## Planner/guard compatibility diagnostic

The preserved v2 guard insets the known room boundary and then applies its clearance floor, giving a hard admissible altitude range of 1.05–2.95 m. The existing voxel planner can list points outside that band. 20 recorded missions contain such routes, with 88 samples whose first listed route point is outside the guard admissible box. A route is not the final issued command, but this proves an interface mismatch that can contribute to stalls. The independent physical collision gates remain authoritative.

A separately retained development-only `volume-probe-1` applies the 0.65 m bound once to the declared 10×10×4 m room, preserving actual-body-clearance and collision gates. Its source, three ceiling regression checks and result are retained. The probe avoided collision and returned home but still failed to search all rooms: correcting this boundary alone did not resolve the traffic deadlock in that replay. It is not part of the frozen v2 cohort and has no fresh qualification. The original profiles are unchanged.

## Remaining limits and next step

This profile is experimental. Scripted slow solid occupants do not establish reliability for arbitrary crowds, abrupt unmodeled movement, sensor loss during an imminent encounter or real flight. The original validated static option remains available.
The cohort blocks promotion. Next: align the measured planner and guard flight volumes and coordinate traffic waiting/refuge waypoints so the vehicle leaves an occupant corridor before crossing, reduce infeasible-command events, and evaluate a new version on another untouched cohort. Reusing these seeds after tuning counts only as development.
