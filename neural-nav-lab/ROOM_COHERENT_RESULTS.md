# Coherent motion planning — 3 December 2026

**Fresh qualification: 0/20, 2 collisions; expected 20; complete: True.**

The selected application model, validated static-room option and every prior frozen candidate remain preserved. No PPO training or model weight update was performed. The frozen PPO remains a bounded residual inside the waypoint controller. This candidate is experimental.

## Implemented change

Planning and independent safety now instantiate the same measured forecast calculations with separate sensor state, trackers, freshness gates, risk memory and immutable snapshots. The forecast preserves the existing 1.8 s response rollout, 2.4 s motion hold check, 0.65 m hard/0.75 m nominal clearance, 0.8 m/s unknown-motion growth, confirmed-motion uncertainty and known geofence. Regression tests compare the refactor against frozen v7 clearance calculations. No scene IDs, actor trajectories, truth boxes, mission goals or planner routes enter the guard.

The planner overlays conservative XY projections of those risk regions on its measured map. It also reserves for a confirmed track being lost at the next 0.1 s observation, using the guard’s retained/unconfirmed state with zero velocity and at least 0.5 m XY half-extent. This adds planning conservatism without changing actual guard limits. Temporary traffic blockages can select reachable, observed-free staging locations with an additional 2.4 s motion margin. A static routing failure stays with the existing recovery logic instead of waiting for a wall to move. The existing <=0.4 m planning arrival region and original physical <0.45 m arrival check remain intact.

A planner-owned advisory guard previews the requested command; the actual guard still recomputes it independently and may veto it. The anticipatory-retreat trigger now uses motion-only hold clearance: a nearby static wall alone cannot masquerade as an approaching actor. Static clearance continues to constrain every command. Certified planned waiting requires both actual and advisory certificates and sufficient motion-only separation.

LiDAR remains 128×13 (CPU adds two vertical rays); observations remain 129 values. Geometry, actor drivers, physical controllers, mission clocks, coverage, beacon result, room-entry, actual body-clearance and stable-return gates remain unchanged. Three additional qualification gates enforce independent risk accounting, <=1e-8 m agreement when rechecking the actual issued command, and certified planned waiting.

## Frozen fresh full missions

| Backend | Recorded | All gates | Collisions |
|---|---:|---:|---:|
| cpu | 16 | 0 | 2 |
| native | 4 | 0 | 0 |

Rooms-completed histogram: {2: 20}. Encounter gate: 20/20. Minimum actual body clearance: -0.0007093345461608724 m (required >=0.20 m).

Independent forecast agreement: 20/20; maximum recheck error 0.0 m. Independent risk-accounting agreement: 20/20. Guard changed the previewed command by >0.10 in 50 control steps. Agreement is not itself proof of safety or mission success.

Failed gates (overlapping):

- `reported_passed`: 20
- `command_clearance`: 18
- `coverage`: 20
- `search`: 20
- `returned`: 14
- `mission_complete`: 20
- `no_collision`: 2
- `body_clearance`: 4

## Retained perception regression

960 correlated static-control scans: 0 confirmed-motion triggers, 0 approaching-hazard triggers. Matched occupant hazards detected in 4/4 positive middle-room sequences. Regression gates passed: True.

These are the fixed v7 perception scenes replayed against the final v8 guard, not new untouched perception qualification. They execute no flight dynamics or PPO. Positive sequence detection is not continuous per-object recall. The original paired v6/v7 controls and all their results remain preserved.


## Final forced native approach regressions

The request is zero velocity; an actual solid Gazebo occupant approaches the starting position. A stationary counterfactual is evaluated against recorded actual actor odometry. No PPO, global route or mission task is executed.

| Seed | Contact | Minimum body clearance | Stationary counterfactual | Escape steps | Uncertified finite bounds |
|---|---|---:|---:|---:|---:|
| 34010001000 | False | 0.590 m | -0.170 m | 41 | 13 |
| 34010001001 | False | 0.802 m | -0.170 m | 44 | 8 |

These two development exposures are not full mission qualification. Explicitly uncertified finite predictions remain failures of the stricter command-bound requirement, even when actual physical avoidance succeeds.


## Preserved development outcomes

The early prototype could park forever at a blocked nominal voxel and confused static routing failure with temporary traffic. Its native run collided while already reporting an infeasible bound; that failure is preserved. Later development fixes restore the existing arrival region and static-recovery behavior, add detection-loss reserve, and separate static/motion retreat triggers. Snapshots identify each actual version.

| Run | Episodes | Reported pass | Collisions | Rooms | Returned | Uncertified steps |
|---|---:|---:|---:|---|---|---|
| development-1 | 1 | 0 | 0 | [2] | [False] | [109] |
| development-2 | 1 | 0 | 0 | [3] | [True] | [248] |
| development-3 | 1 | 0 | 0 | [2] | [False] | [191] |
| development-4 | 1 | 0 | 0 | [2] | [True] | [329] |
| development-5 | 1 | 0 | 0 | [2] | [True] | [18] |
| native-development-1 | 1 | 0 | 1 | [2] | [False] | [124] |
| native-development-2 | 1 | 0 | 0 | [2] | [False] | [442] |

Development data did not replace any frozen fresh case. A physically completed development mission with uncertified commands is not a qualified model. The exact collision trace is in `development-collision-postmortem.json`.

## Reproduce

Run from the lab root using the existing local virtual environment and ROS 2 Lyrical/Gazebo Jetty installation.

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/room_coherent_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/room_coherent_holdout.py --run
PYTHONPATH=$PWD OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/room_coherent_perception_replay.py
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_coherent.py
```

The full-mission harness resumes exact model/source identities, keeps recorded failures and never replaces seeds. Its exit status is failure when qualification fails. Protocol, source snapshot, original scene validation, per-step traces, consistency audits and verdict are in `experiments/room_coherent_holdout_1`. Diagnostic completion alone is not a pass; read their JSON gates.

For a separate native replay, source `/opt/ros/lyrical/setup.bash`, set a distinct `GZ_PARTITION`, and run `scripts/room_coherent_mission.py --backend native --seed SEED --beacon both --output NEW_DIRECTORY`. The independent approach diagnostic uses `scripts/room_coherent_encounter.py --output NEW_DIRECTORY`.

## Limits and next step

Scripted actors, supplied floor-plan navigation, correlated paired beacon conditions and simulation localization do not establish arbitrary crowds or real-flight safety. Matching two forecasts can make their assumptions consistent while both remain incomplete. Every physical collision/clearance and mission requirement stays independently authoritative.

Next: plan time-dependent crossing and certified backup trajectories that preserve a feasible escape before entering passages or losing a track. The current spatial union of future risk can block valid timed routes, while late intervention can leave no certified command. Validate those trajectories with the captured infeasible-state, nearby-clutter and native vertical regressions before more PPO training or promotion. Do not lower clearance or task gates to obtain a pass.

## Recorded infeasible-state diagnostics

These are separate development/postmortem replays. They stop before actuating the captured command and replace no frozen outcome. Dense searches inspect 4,765 3D commands under the same retained measured forecast. A finite search with zero successes alone is not a continuous impossibility proof.

| Snapshot | Sampled best bound | Certified samples | First-step upper bound | All commands fail first-step model margin |
|---|---:|---:|---:|---|
| feasibility-diagnostic-1 | 0.504 m | 0 | 1.445 m | False |
| collision-feasibility-1 | 0.206 m | 0 | 0.241 m | True |

At the collision-state snapshot, the nearest retained point and acceleration limit bound every first-step modeled clearance by 0.241 m, below the required 0.65 m. This proves that state was already uncertifiable under the guard model; it does not prove physical contact unavoidable. The native/CPU safety system needs earlier state avoidance and adequate 3D escape authority.

The earlier snapshot also exposed false motion association onto adjacent fixed clutter. In an evaluator-only counterfactual, retaining all original static points and actual occupant raw hazards while removing the false moving proxy changed the same escape command’s bound from 0.504 m to 1.338 m. Simulator truth was used only to label this diagnosis; it was not supplied to the controller.

Reproduce the offline analysis with `PYTHONPATH=$PWD .venv/bin/python scripts/report_coherent_feasibility.py`. Re-capture an independent development snapshot using `scripts/audit_coherent_feasibility.py --seed 34010000001 --output NEW_DIRECTORY`, or `--seed 37010000001 --min-step 2042` for the collision-state replay. The first-step bound and source snapshots are in the diagnostic result folders.

![Evaluator-only command-space postmortem](experiments/room_coherent_holdout_1/association-postmortem.png)

## Separate development follow-up

[Association and full 3D escape results](ROOM_ASSOCIATED_DEVELOPMENT.md) document a tighter measured association and vertical/diagonal safety candidates. The original two recorded collisions remain failures of the frozen v8 cohort. The follow-up passed native ceiling/floor escape regressions and avoided contact on the retained collision-scene replay, but still failed full mission gates. It is not a newly qualified model and was not promoted.
