# Connected-room exploration and coverage — 29 November 2026

Supplied-floor-plan three-room inspection, horizontal LiDAR visibility; not unknown-room discovery or volumetric survivor search.

The new opt-in executive inspects three connected rooms with offset doorways. A supplied floor plan defines the room interiors, adjacency and portal staging points. The executive enters rooms in order, searches at a vantage point, and tries additional vantages only if measured coverage is insufficient. Transit through a doorway does not count as a room search. Return follows portal staging points through rooms already entered, then uses the existing measured-pose braking and stable home hold. No model weights or frozen safety/controller files changed.

Coverage is an explicit metric: 0.5 m horizontal interior cell centres, excluding a 0.4 m boundary margin; a cell needs three distinct fresh horizontal LiDAR frames (age at most 0.35 s), with each ray stopping 0.25 m before its measured hit. Room completion requires measured entry and at least 85% coverage. The evaluator separately raycasts from actual simulation poses against true geometry and requires all three actual room entries plus at least 80% reference coverage. Truth is confined to the simulator, sensor adapter and evaluator; it is not passed to the navigation agent. The beacon model and distinct-packet confirmation rule are unchanged.

| Case | Seed | Beacon | Pass | Rooms | Measured / reference coverage | Home error | Sim seconds |
|---|---:|---|---|---:|---|---:|---:|
| v3-cpu-evaluation | 28010000000 | present | True | 3 | 100%, 100%, 100% / 100%, 100%, 100% | 0.1027 m | 50.6 |
| v3-cpu-evaluation | 28010000000 | absent | True | 3 | 100%, 100%, 100% / 100%, 100%, 100% | 0.1027 m | 50.6 |
| v3-cpu-evaluation | 28010000001 | present | True | 3 | 100%, 100%, 100% / 100%, 100%, 100% | 0.0866 m | 47.2 |
| v3-cpu-evaluation | 28010000001 | absent | True | 3 | 100%, 100%, 100% / 100%, 100%, 100% | 0.0866 m | 47.2 |
| v3-native-evaluation | 28010001000 | present | True | 3 | 100%, 100%, 100% / 100%, 100%, 100% | 0.0289 m | 76.3 |
| v3-native-evaluation | 28010001000 | absent | True | 3 | 100%, 100%, 100% / 100%, 100%, 100% | 0.0083 m | 84.8 |
| v3-dashboard-native | 25000000000 | present | True | 3 | 100%, 100%, 100% / 100%, 100%, 100% | 0.0200 m | 75.4 |

Initial evaluation complete: True. Passing evaluation: True. Observed collisions: 0.

The six declared evaluation missions comprise two CPU scene seeds and one native scene seed, each paired present/absent. A dashboard demonstration, when listed, is additional evidence. This is initial development acceptance, not a new held-out release qualification. The 40-mission three-area default remains intact; connected-room mode remains experimental and opt-in.

## Debugging evidence

Revision 1 correctly failed two CPU episodes after only two room searches, then returned safely. Revision 2 added portal staging, but CPU navigation still failed. Inspection found a reset-adapter bug: its initial registered LiDAR frame came from the parent scene, although the plant had already moved to the new room layout. That phantom geometry entered the planner. Revision 3 recreates the sensor pipeline after installing the room scene and before its first controller observation. A regression test checks initial scan registration on both failed seeds. Portal staging and the bounded return path are retained. Source snapshots for revisions 1 and 2, failed rows and interrupted superseded runs remain in the workspace. No failed episode was relabelled as a success.

## Validation and use

Full application regressions: 799 passed, 2 skipped. Final navigation tests: 146 passed. Final application integration tests: 73 passed. Logs are under `experiments/room_exploration_3/quality`; they include coverage freshness/occlusion, room-entry gates, portal handling, initial-scan registration and CLI/HTTP integrity checks. The final CLI room-routing case was added after the full application run and is covered by the final integration run. Type checking: 64 source files clean.

From the lab directory (fresh output directories required):

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_exploration_mission.py --seed 28010000000 --count 2 --beacon both --output results/my-room-cpu
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_rooms_reproduction
.venv/bin/python scripts/room_exploration_mission.py --seed 28010001000 --beacon both --backend native --output results/my-room-native
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_exploration.py
```

Use `--resume` only with the exact saved identity. It resumes uncompleted episodes, not an interrupted physical flight. The identity includes the room-world adapter hash as well as the executive, runner and model hashes.

From the application root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --room-exploration --backend native --gazebo-window
```

In the dashboard choose “Connected rooms + coverage (experimental)”. Horizontal coverage cells are blue; room completion and coverage percentages appear beside the flight state. Choose Native Gazebo and the live-window checkbox to inspect the three-room scene. The cutaway hides only the outer boundaries in the viewer; interior walls remain solid, visible obstacles in physics and sensing. Close Gazebo view after completion to release the job.

## Limits and next step

This is floor-plan-assisted exploration of three rectangular rooms with randomized doorway offsets, height and heading. It does not discover an unknown floor plan, evaluate visual survivor recognition, or measure full 3D volume coverage. This scene currently has static walls, without interior clutter or dynamic occupants. Prior moving-obstacle/outage qualification is unchanged and does not automatically qualify this new geometry. All work used local CPU/software-rendered Gazebo; no paid cloud or new training was used.

Next: test unseen connected-room layouts and interior clutter before promoting this mode; unknown-floor-plan frontier discovery is a separate capability.
