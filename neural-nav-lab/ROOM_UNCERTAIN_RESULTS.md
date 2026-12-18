# Unconfirmed-motion safety — 2 December 2026

**Fresh cohort: 0/20 qualified, 0 collisions; 20 expected; complete: True.**

This is an experimental candidate, not an application default. The validated static-room profile and all earlier results remain preserved. No PPO training or weight changes were performed. The frozen PPO remains a bounded residual inside the waypoint controller.

## Changes tested

The independent guard can now select a clearance-improving emergency command even before a motion track is confirmed. An infeasible command remains explicitly uncertified. Measured approaching returns and retained uncertain tracks receive a conservative isotropic 0.8 m/s reachable envelope. Measured long surfaces and stable object anchors suppress only that extra uncertainty expansion; ordinary point-clearance checks remain active. Freshness failures still force zero-command holds.

LiDAR changed from 64×13 to 128×13 (CPU adds two vertical rays); sensor clustering changed from 0.90 m to 0.35 m to reduce merging of occupants with nearby clutter. The canonical policy observation remains 129 values. Geometry, scripted actors, physical controller, deadlines, mission coverage/return requirements and 0.65 m modeled command-clearance gate are unchanged. This is a combined-stack experiment, not a paired sensor-resolution benchmark.

## Frozen fresh results

| Backend | Recorded | Observed task/physical gates* | Qualified | Collisions |
|---|---:|---:|---:|---:|
| cpu | 16 | 0 | 0 | 0 |
| native | 4 | 0 | 0 | 0 |

*All independent task, encounter, freshness, actual speed, body-clearance, collision, coverage, return and settling gates; excludes only the modeled command-clearance gate and composite pass flag. This is not qualification.

Failed gates (overlapping):

- `reported_passed`: 20
- `command_clearance`: 20
- `coverage`: 20
- `body_clearance`: 4
- `real_encounter`: 16
- `search`: 20
- `returned`: 8
- `mission_complete`: 20

Minimum recorded actual body clearance: 0.12163381324644282 m (required >=0.20 m). Real-encounter gate passed in 4/20 cases. Rooms-completed histogram: {1: 18, 2: 2}.


## Development and retained collision replays

These are development data and are not fresh qualification evidence. Every recorded failure is retained. `native-final-replay-*` uses the final candidate; earlier folders contain preceding prototypes. A collision-free stall is a failed mission.

| Run | Episodes | Qualified | Collisions | Rooms reached |
|---|---:|---:|---:|---|
| development-1 | 1 | 0 | 0 | [1] |
| development-2 | 1 | 0 | 0 | [1] |
| development-3 | 1 | 0 | 0 | [1] |
| development-4 | 1 | 0 | 0 | [1] |
| development-5 | 1 | 0 | 0 | [1] |
| development-6 | 1 | 0 | 0 | [1] |
| development-7 | 1 | 0 | 0 | [1] |
| native-dense-replay-a | 1 | 0 | 0 | [1] |
| native-dense-replay-b | 2 | 0 | 0 | [1, 1] |
| native-final-replay-a | 1 | 0 | 0 | [1] |
| native-final-replay-b | 2 | 0 | 0 | [1, 1] |
| native-replay-a | 1 | 0 | 0 | [1] |
| native-replay-b | 2 | 0 | 0 | [1, 1] |

The final retained-seed Gazebo replays must also satisfy the real-encounter gate. A replay that stays in the first room does not reproduce the original contact opportunity; its lack of collision is not an end-to-end validation of emergency escape. The targeted unit regression establishes the formerly missing control branch, not physical collision immunity.

## Reproduce

Run from the lab root. Native runs require ROS 2 Lyrical and Gazebo Jetty already installed locally.

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/room_uncertain_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/room_uncertain_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_uncertain.py
```

The cohort verifies source/model hashes and resumes only exact identities; recorded failures are never retried. Protocol, source snapshot, scene descriptions, traces and verdict are in `experiments/room_uncertain_holdout_1`. For an independent replay use a new output directory with `scripts/room_uncertain_mission.py`; native commands must source `/opt/ros/lyrical/setup.bash` and use a distinct `GZ_PARTITION`.

## Limits and next step

Qualification requires every frozen mission gate, including actual collision/body clearance, three-room coverage, beacon result, stable home return and command certification. Scripted actors, supplied floor-plan navigation and simulation-only localization do not establish arbitrary-crowd or real-flight safety. Paired beacon conditions are not statistically independent scenes.

Zero collisions alone cannot establish improved traffic avoidance: cases that never reach the occupied corridor fail the required real-encounter gate. Detector false-alarm/recall claims require a separate offline truth-labeled perception benchmark; intervention counts alone cannot prove them.

Next: diagnose the dominant failed mission gate from retained traces before another training campaign. Keep the validated static-room option available; do not promote this candidate unless the complete frozen qualification passes.

## Offline perception diagnostic

These eight development scan sequences execute no flight dynamics and do not qualify the policy. Each contains 120 correlated noisy/delayed scans along a small camera trajectory. Static controls contain no occupants, so any motion/range-approach trigger there is false. Simulator truth is used only to synthesize scans and score outputs after the guard call.

| Seed | Zone | Occupants | Confirmed-motion scans | Raw-hazard scans |
|---|---|---|---:|---:|
| 34010000000 | first_room | False | 27 / 120 | 0 / 120 |
| 34010000000 | first_room | True | 27 / 120 | 0 / 120 |
| 34010000000 | middle_room | False | 5 / 120 | 116 / 120 |
| 34010000000 | middle_room | True | 63 / 120 | 116 / 120 |
| 34010000001 | first_room | False | 22 / 120 | 0 / 120 |
| 34010000001 | first_room | True | 22 / 120 | 0 / 120 |
| 34010000001 | middle_room | False | 16 / 120 | 40 / 120 |
| 34010000001 | middle_room | True | 80 / 120 | 115 / 120 |

The static controls expose false motion and approach triggers. This supports investigating scan association and changing-face geometry before retraining. The actor-present any-risk score is not per-object recall, association accuracy or proof of collision avoidance. Raw point matching allows 0.20 m registration margin and counts retained points repeatedly.

Reproduce with `PYTHONPATH=$PWD OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/benchmark_room_uncertain_perception.py`. Sources, per-frame scores and scope are preserved in `experiments/room_uncertain_perception_diagnostic_1`.
