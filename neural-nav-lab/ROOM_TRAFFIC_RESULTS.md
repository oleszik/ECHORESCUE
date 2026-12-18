# Moving-occupant room validation — 30 November 2026

**NOT QUALIFIED: 8/20 recorded missions passed; 7 observed collisions. Expected 20; complete: True.**

This separate experimental room profile uses the unchanged frozen PPO with a new independent measured-motion guard and a bounded traffic wait. The validated static-room profile, original traffic controller, application defaults, model weights and historical evidence are unchanged. No reinforcement-learning retraining was performed in this task. A passing development run is not qualification.

## Actual fresh-cohort results

| Backend | Passed / recorded | Collisions | Returned home | Three rooms |
|---|---:|---:|---:|---:|
| cpu | 6 / 16 | 6 | 10 | 10 |
| native | 2 / 4 | 1 | 3 | 3 |

Worst sampled actual body clearance: -0.033 m; worst moving-body clearance: -0.033 m. Maximum horizontal coverage overstatement: 5.3 percentage points. Clearance uses the existing 0.22 m vehicle collision radius. Continuous relative swept collision checks also run between steps; zero observed collisions is not a hardware safety guarantee.

Failed gates: reported_passed: 12, coverage: 7, no_collision: 7, body_clearance: 7, moving_body_clearance: 7, search: 7, returned: 7, mission_complete: 12.

![Actual benchmark](experiments/room_traffic_holdout_1/benchmark.png)

## Implementation and test scope

Two solid, vertical 0.5 m-wide occupants move continuously in the cluttered connected-room scene. One traverses the middle-room detour corridor (2.2 m sinusoidal amplitude); the other crosses the third-room inspection route (1.7 m amplitude). Speeds are at most 0.408 m/s. All trajectories are validated against static geometry. Gazebo drives physical collision bodies with VelocityControl and measures actual odometry; the drone is never teleported. CPU simulation uses the same scene and relative swept collision evaluation. Paths, object poses and boxes are environment/evaluator inputs only. They are never supplied to navigation or safety.

The new guard combines recent registered finite LiDAR returns with independent compact-object tracks. Fresh tracks with at least five observations and measured speed above 0.15 m/s are projected over a 1.8 s vehicle-response rollout, with expanding uncertainty. Stationary furniture remains guarded by measured point clearance. Nominal clearance is 0.75 m; every nonzero issued command must satisfy the 0.65 m hard predicted floor. Unknown/stale sensing holds motion and requires three fresh frames plus a gradual ramp. Acoustic sensing remains simulated but does not authorize blind route progress in this profile. These are modeled clearance certificates, not hardware certification.

The established trusted-range 3D planner is retained. The candidate waits up to 200 steps without meaningful progress before the existing bounded site/return recovery acts; it never manufactures a completed room. Original per-leg/overall mission deadlines still apply. The plant, sensor clock and map continue for exactly one reset through three room searches and measured-trail return. Coverage remains planar visibility at flight height, not full 3D search or human recognition.

The protocol froze all candidate/harness/test hashes and the model before running untouched CPU seeds 31010000000–31010000007 and Gazebo seeds 31010001000–31010001001. Each is paired beacon present/absent (16 CPU + 4 native). Paired episodes are not independent statistical samples. No recorded failure is retried and no seed is replaced. These are a new distribution with moving occupants, not a paired comparison against the earlier 20/20 static-room cohort.

All 20 must pass the unchanged three-room 85% measured / 80% reference coverage, correct synthetic beacon, collision, one-reset, home return and stable-hold gates. Additional dynamic gates require >=10 steps within 2 m of an occupant, >=0.5 m measured occupant displacement, >=0.20 m actual body/moving-body clearance, <=0.15 m native trajectory error, <=10 percentage points coverage overstatement, and independent raw-trace command/clearance rechecks. Missing, duplicate or unrecorded episodes prevent qualification. Source and model fingerprints are checked throughout.

## Preserved development results

| Development directory | Recorded | Passed | Collisions |
|---|---:|---:|---:|
| development-1 | 2 | 0 | 0 |
| development-2 | 2 | 0 | 0 |
| development-3 | 2 | 0 | 0 |
| development-4 | 2 | 0 | 0 |
| development-5 | 2 | 0 | 0 |
| development-6 | 2 | 0 | 0 |
| native-development-1 | 1 | 0 | 0 |
| native-development-2 | 1 | 1 | 0 |
| native-development-4 | 1 | 0 | 0 |

Initial development used a tighter 1.35 m middle-occupant amplitude. Treating every unclassified compact cluster as moving caused over-conservative stalls; the final guard requires confirmed measured motion. Level-restricted planning and transient-only mapping also regressed navigation and were removed. All changed development sources are retained beside their results. The final scene uses a wider middle-occupant sweep to expose traffic-clearance windows without reducing clearance gates. This was changed before fresh-cohort freezing; old development results are not fresh evidence.

## Reproducible commands

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/room_traffic_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/room_traffic_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_traffic.py
```

The fixed harness resumes only missing episodes with exact identities; recorded failures remain failures. It returns nonzero if the cohort fails. For a cold replay, choose a new output directory:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_traffic_mission.py --seed 31010000000 --beacon both --output results/my-room-traffic-cpu
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_room_traffic_replay
.venv/bin/python scripts/room_traffic_mission.py --backend native --seed 31010001000 --beacon both --output results/my-room-traffic-native
```

Raw per-episode traces, protocol, source snapshots, worker logs, independent gates and quality logs are in `experiments/room_traffic_holdout_1`. Development results remain in `results/room-traffic`.

## Collision postmortem

7/7 observed collisions occurred while the issued command was zero; 7 had fresh LiDAR at the last control step. The guard can predict that holding violates its clearance floor, find no feasible candidate, then default to zero. A moving occupant can continue into that stationary vehicle. Consequently a passing audit of nonzero commands does not establish collision avoidance. This is a demonstrated blocker, not just a missing test.

![Retained collision trace](experiments/room_traffic_holdout_1/collision-postmortem.png)

## Software validation

207 navigation/evaluation tests passed, including 26 new motion-safety, world-generation, transient-map, bounded-wait and acceptance-accounting checks. The application preservation check found no unexpected changes and verified all 135 original frozen release files and 13 original workspace files. Passing software tests did not qualify this candidate: the physical fresh-cohort gates are authoritative. Raw quality logs are bundled.

## Limits and next step

This profile is experimental and is not selected by the application default. Scripted slow solid occupants do not establish reliability for arbitrary people, crowds, sensor outages during an imminent encounter, irregular motion or real flight. The original validated static-room option remains available.
The failed cohort blocks promotion. Next: make unsafe-hold detection trigger an early feasible retreat or independently validated emergency escape, preserve conservative clearance accounting, and resolve traffic deadlocks; then validate a new version on a different untouched cohort. Re-running these seeds after tuning is development evidence only.
