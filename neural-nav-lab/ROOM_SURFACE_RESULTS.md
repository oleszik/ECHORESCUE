# Surface-evidence motion tracking — 2 December 2026

**Fresh missions: 0/20 qualified, 0 collisions; expected 20; complete: True.**

The validated application profile, all previous rejected candidates and model weights remain preserved. This candidate is experimental. No PPO training or model weight update was performed; the frozen policy remains a bounded residual inside the waypoint controller.

## What changed

A changing cluster centre is no longer enough to establish object motion. Registered current returns must occupy previously observed free space: a 0.7–1.8 s scan history, >0.18 m XY novelty, >0.18 m prior range separation supported by at least two neighboring rays, and a compact region with at least four returns, vertical extent >0.25 m and at least two XY samples. A measured-motion flag lasts at most 0.5 s without new support. The independent navigation and guard trackers have separate instances.

The new approach triggers use these supported returns instead of sector-quantile range changes. Static wall/object returns still enter ordinary point-clearance checks. Track-independent best-effort escape, explicit infeasibility reporting, freshness holds and the 0.8 m/s unknown-motion envelope are unchanged. LiDAR remains 128×13 (CPU adds two vertical rays); policy observations remain 129 values. Geometry, physical controllers, mission deadlines, room/entry/beacon/return criteria and all clearance gates remain unchanged from v6. No scene IDs, actor trajectories, goals or truth boxes are inputs to the guard.

## Fresh full-mission qualification

| Backend | Recorded | Observed task/physical gates* | Qualified | Collisions |
|---|---:|---:|---:|---:|
| cpu | 16 | 0 | 0 | 0 |
| native | 4 | 0 | 0 | 0 |

*Excludes only the modeled command-clearance gate and composite pass flag. Actual coverage, encounter, freshness, command speed, collision, body clearance and stable return gates still apply. This is not qualification.

Minimum recorded body clearance: 0.159384552381703 m (required >=0.20 m). Encounter gate: 20/20. Rooms-completed histogram: {2: 20}.

Planner cruise requests altered while uncertain hazards were present: 8414 steps. See `planner-guard-disagreement.json`; this records a symptom, not a causal proof.

Failed gates (overlapping):

- `reported_passed`: 20
- `command_clearance`: 20
- `coverage`: 20
- `search`: 20
- `mission_complete`: 20
- `returned`: 5
- `body_clearance`: 2

## Untouched perception controls

960 correlated static-control scans: 0 confirmed-motion triggers, 0 approaching-hazard triggers. Matched occupant hazards detected in 4/4 positive middle-room sequences. Control gates passed: True.

The four untouched seeds each have first/middle room camera trajectories, with and without occupants: 16 sequences ×120 scans =1,920 scans. Simulator truth is used only for scan generation and scoring after the guard call. These are scan replays without dynamics or policy execution. The positive gate requires some matched detections per sequence, not continuous detection or per-object recall. Matched points allow a 0.20 m registration margin and retained points are counted repeatedly.

| Same static scan controls | Scans | Confirmed-motion scans | Approaching-hazard scans |
|---|---:|---:|---:|
| Frozen v6 baseline | 960 | 127 | 242 |
| Surface evidence v7 | 960 | 0 | 0 |

Both stacks received the same deterministic seeded noisy/delayed scan sequences. This comparison measures false triggers in these static scenes; it does not prove general detector recall or flight safety.


## Controlled Gazebo approach exposure

The drone requests zero velocity while an occupant approaches its starting position. Unlike a full mission that can stall before reaching traffic, both scenarios force a close encounter. Scene setup changes the drone start and first-occupant phase; no PPO or mission task is executed. Actual odometry/contacts and relative swept collisions score the outcome. The stationary counterfactual is the clearance a drone held at its start would have had against the recorded actual actor trajectory.

| Seed | Contact | Minimum body clearance | Stationary counterfactual | Escape steps | Uncertified finite bounds |
|---|---|---:|---:|---:|---:|
| 34010001000 | False | 0.312 m | -0.170 m | 48 | 39 |
| 34010001001 | False | 0.338 m | -0.170 m | 67 | 50 |

The first escape commands occurred with zero confirmed tracks in both encounters (steps 30 and 18). The recorded traces include 29 and 42 nonzero escape steps without a confirmed track.

Both recorded encounters avoided physical contact and maintained >=0.20 m body clearance. Their infeasible modeled bounds remain explicit failures of the stricter command-certificate requirement. These are development diagnostics, not full mission or safety qualification. An earlier encounter recorder failed on NumPy JSON serialization; its error and source are retained in `results/room-surface/encounter-development-2`, and no numerical outcome is claimed for that run.


## Development and retained collision seeds

Every recorded mission outcome is preserved. The initial short-history prototype and selected longer-history candidate differ; one successful CPU development flight does not qualify either stack.

| Run | Episodes | Reported pass | Collisions | Rooms completed | Encounter steps |
|---|---:|---:|---:|---|---|
| development-1 | 1 | 1 | 0 | [3] | [539] |
| development-2 | 2 | 0 | 0 | [2, 2] | [617, 617] |
| native-development-2 | 1 | 0 | 0 | [2] | [807] |
| native-retained-2 | 2 | 0 | 0 | [2, 2] | [1232, 283] |

## Reproduce

Run from the lab root; all computing is local. Native commands use the installed ROS 2 Lyrical/Gazebo Jetty stack.

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/room_surface_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/room_surface_holdout.py --run
PYTHONPATH=$PWD OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/room_surface_perception_holdout.py
PYTHONPATH=$PWD OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/room_surface_perception_baseline.py
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_surface.py
```

The full-mission harness verifies frozen model/source hashes and resumes exact identities without retrying recorded failures. Frozen protocol, source snapshots, scenes, per-step traces and gate verdicts are in `experiments/room_surface_holdout_1`. For a separate native replay, source `/opt/ros/lyrical/setup.bash`, set a distinct `GZ_PARTITION`, and run `scripts/room_surface_mission.py --backend native --seed SEED --beacon both --output NEW_DIRECTORY`. The independent approach diagnostic uses `scripts/room_surface_encounter.py --output NEW_DIRECTORY`.

![Actual perception comparison and forced native approach](experiments/room_surface_holdout_1/benchmark.png)

## Limits and next step

No arbitrary crowds or real flight are qualified. Scripted actors, supplied floor-plan navigation, correlated paired beacon conditions and simulation-only localization limit these results. Zero contacts do not establish the required clearance margins or successful mission completion.

Next: use the frozen full-mission failures to resolve the planner/guard disagreement around genuinely moving bodies, keeping the improved static controls and controlled approach exposures as regressions. Tighten measured motion/uncertainty estimates before more PPO training; do not lower safety or task gates to promote this candidate.
