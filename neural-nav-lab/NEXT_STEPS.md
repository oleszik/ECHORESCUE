# Complete assigned-zone mission milestone

The frozen search-and-return executive passed 24/24 fresh CPU and 8/8 native Gazebo missions, with zero collisions. It is available through `echorescue neural mission`; the assigned-zone synthetic-beacon scope and actual results are in [SEARCH_RETURN_RESULTS.md](SEARCH_RETURN_RESULTS.md). Use this bounded workflow now; no further training is required for it. Wider building search and human detection remain separate optional objectives.

# Current release milestone

The finite Simulation Release 1.0 supersedes the historical next-step proposals below. See [release instructions](SIMULATION_RELEASE_1.md) and [actual qualification](SIMULATION_RELEASE_1_RESULTS.md). After its declared gates and installed-copy checks pass, stop mandatory training: use the frozen release for demonstrations or application integration. Broader research is optional and outside this release.

# EchoRescue navigation milestones and next step

## V14 expanded qualification — not promoted

The frozen controller passed all 60 new native flights, with zero collisions. CPU regression completed at 456/470 goals: 10 doorway and 4 two-actor crossing timeouts, with zero collisions. Static, V7, V8 and V9 profiles passed in full; V6 reached 86/100 and failed its 95% gate. All 106 tests and 530 independent command audits passed. The promotion guard refused the failed result and retained V10. See [expanded actual results](V14_EXPANDED_RESULTS.md).

Next: diagnose the safety/planner interaction that stalls goal progress in doorways and two-actor encounters. Use these retained failures as development cases, preserve collision/freshness limits, then freeze a revised controller before testing new untouched cohorts. Keep one drone; joint sensor faults and multi-drone work remain later steps.

## V14 initial recovery gate passed

V14 reached 90/90 CPU goals and 15/15 native Gazebo goals without collision or timeout; all 103 tests and 105 independent command audits passed. Every native case included a nearby post-outage reversal. Fresh LiDAR or acoustic emergency authority can continue evasion while the normal follower confirms scans/ramps; both stale or invalid pose/velocity commands zero. Existing PPO weights remain unchanged. See [actual V14 results](EVASIVE_V14_RESULTS.md).

The expanded follow-up above is complete and blocks default promotion. V10 remains the default within its original scope.

V12 and V13 are retained as rejected revisions (2/15 and 1/15 native collisions respectively). Their failures informed development, with a separate untouched V14 final cohort.

## V11 near-conflict result — rejected

Acoustic emergency backup reached 90/90 CPU and 14/15 native goals. A native collision at 20.52 s occurred after LiDAR delivery resumed at 7.88 s; the control LiDAR age was 0.12 s. The paired stop/reacquire baseline reached 30/90 CPU and 5/15 native goals. All 87 tests and 210 contract audits passed, demonstrating that contract compliance alone does not establish collision freedom. See [V11 actual results](CONFLICT_V11_RESULTS.md). V10 remains the qualified default for its original scope.

That handoff investigation is recorded in V12–V14 above. Earlier-family regression and larger native qualification remain necessary before promotion.

## V10 milestone

V10 qualified bounded LiDAR delivery outages and hidden turns: 600/600 CPU routes, 60/60 native Gazebo flights, zero collisions, 470/470 earlier-family CPU regressions and 80 tests. All 660 cold traces passed independent freshness/reacquisition/ramp audits. Three fine-tunes did not improve the base policy; the new behavior comes from independent recovery guards with unchanged V9 weights. See [actual V10 results](OUTAGE_V10_RESULTS.md).

V11 completed the nearer-conflict acoustic comparison on separate development and cold cohorts. Keep one drone. Current tests retain IMU/localization and bound actor/outage placement; they do not establish safety if an actor advances into a stationary blind drone.

## V9 milestone

V9 removed the programmed survey hover and added rapid visible reversals, including after re-occlusion. The frozen stack passed 600/600 CPU routes and 60/60 native Gazebo flights with zero collisions; 380/380 earlier-family CPU regressions and 74 tests passed. It uses denser LiDAR and unchanged V8 PPO weights, selected over three fine-tunes on separate development cases. See [V9 actual results](CONTINUOUS_V9_RESULTS.md).

Next: qualify longer sensor outages and unpredictable hidden motion with uncertainty-aware recovery on fresh cohorts. Keep one drone until these pass. Partial returns can maintain tracks through some geometric gaps; full track loss, persistent identity and arbitrary hidden-motion inference remain unqualified.

## V8 milestone

V8 varied physical screen placement and reveal distance, then tested surveyed re-occlusion. The frozen selected policy passed 900/900 CPU routes and 90/90 native Gazebo flights, with zero collisions. All 69 tests passed; old-family CPU regressions reached 290/290 goals. See [V8 actual results](REVEAL_V8_RESULTS.md).

Next: remove the fixed survey hold and qualify continuous-flight re-occlusion with abrupt reversals on fresh cohorts. Keep one drone until this passes. Long-term hidden-motion inference, realistic acoustics and real aircraft remain unqualified.

## Prior milestone notes

V7 added physical occlusion and nonperiodic stop/start schedules. The selected policy passed 900/900 new CPU routes and 90/90 native Gazebo flights without collision; static regression was 99/100 (one timeout) and V6 moving regression 100/100. See [V7 results](STRESS_V7_RESULTS.md).

Next: randomize screen placement and reveal distance, test longer re-occlusion, abrupt reversals and sensor outages, then repeat separate holdouts before adding a second drone.

The V6 measured-map/PPO/predictive-safety system passed 1,000/1,000 fresh CPU routes, 100/100 native Gazebo flights and 100/100 previous static routes, with zero observed collisions. All 61 automated tests pass. See [actual results and retained failures](DYNAMIC_V6_RESULTS.md).

Next: add stop/start and nonperiodic obstacle motion plus partial occlusion, then validate uncertainty-aware prediction and explicit safe waiting on fresh holdouts. Keep one drone until those harder cases pass. Realistic acoustics, heading-estimation error, real flight and multiple drones remain unqualified.

## Earlier milestone history

The room shell is now hidden by a GUI-only rendering plugin on every frame. It no longer depends on one-time wireframe toggles. The plugin stays loaded while physics servers restart; wall collision geometry and server-side LiDAR are unchanged. Live audit files show five hidden enclosing surfaces and zero nonzero visibility masks across consecutive replays.

## Measured development baseline

Run `.venv/bin/python scripts/detour_benchmark.py` from this directory.

| Case | Direct route obstructed | Outcome |
|---|---|---|
| Two blocks | Two intersections | Goal reached without collision |
| Broad full-height barrier | One intersection | Timeout after 240 steps; no collision |
| Offset doorway | One intersection | Timeout after 240 steps; no collision |

Raw traces: `benchmarks/detour_development_results.json`. These are three explicit development cases, not a held-out qualification. They expose limits that the sparse randomized benchmark did not establish.

## Next implementation step

1. Build a fixed benchmark of guaranteed blocked-but-reachable routes: varied wall widths, offset doorways, corridors and U-shaped traps. Keep development scenes separate from untouched final scenes and include open-route controls.
2. Add a sensor-built occupancy map and route planner that provides intermediate waypoints to the existing PPO local controller. Compare this clearly labelled planner-assisted stack against the unchanged PPO/reactive baseline; no ground-truth obstacle map should be given to the deployed controller.
3. Train/refine local navigation on a progressive detour curriculum. Measure success, collisions, timeouts, path length, travel time and interventions across multiple seeds.
4. Require success on fresh obstructed CPU scenes and then physical Gazebo routes before expanding to multiple drones. Stable hover/reset behavior and sensor faults also need explicit validation.

The selected model remains a useful local avoidance baseline. It is not yet a broadly qualified route-finding system.

## Persistent cutaway build

```bash
source /opt/ros/lyrical/setup.bash
cmake -S gui_cutaway -B gui_cutaway/build
cmake --build gui_cutaway/build -j2
export GZ_PARTITION=echorescue_neural_persistent_cutaway QT_QPA_PLATFORM=xcb
.venv/bin/python scripts/gazebo_live.py
```

The viewer loads `EchoRescueCutaway` only in the GUI process. It continuously hides room boundary models 1–5, retaining the floor and actual obstacles. Closing Gazebo stops the demo.

## Completed v3 milestone

The sensor-only voxel map, A* waypoint planner, all-heading PPO training and progressive detour fine-tuning are implemented. The frozen candidate passed500/500 fresh CPU routes and30/30 fresh native Gazebo routes without collision. See [PLANNER_V3_RESULTS.md](PLANNER_V3_RESULTS.md) for the full protocol, matched ablations, fault/settling checks and reproducible commands. Further expansion remains bounded by the limitations in that report.

## Completed v4 generalization milestone

Three fine-tuning seeds were trained and compared on separate development routes. The frozen selected model passed 1,000/1,000 new CPU routes and 100/100 fresh native Gazebo flights, with zero observed collisions and all arrival-settling checks passed. See [GENERALIZATION_V4_RESULTS.md](GENERALIZATION_V4_RESULTS.md).

The next qualification should validate body/world coordinate conventions under random headings, then add localized-pose errors and time-registered sensor delay. Moving obstacles and realistic acoustic propagation remain later work. V4 is qualified only on the bounded static procedural layouts with exact localization described in its report; expansion to multiple drones remains premature.

## Completed V5 robustness milestone

The frozen V5 stack passed 1,000/1,000 CPU routes and 100/100 native Gazebo flights with random initial headings, bounded localization bias/walk and delayed LiDAR. Zero collisions were observed and all arrival-settling checks passed. See [ROBUSTNESS_V5_RESULTS.md](ROBUSTNESS_V5_RESULTS.md).

Next: introduce moving obstacles with time-aware free-space clearing, obstacle motion prediction and emergency braking/replanning. The current occupancy map assumes static obstacles, so simply adding moving people would leave persistent ghost obstacles. Keep this single-drone and compare against the preserved static baseline before expanding to multiple drones. Heading-estimation error, unbounded drift and real flight remain unqualified.

## Moving-room uncertainty follow-up — 2 December 2026

The `room_uncertain` experiment is separate from the qualified static-room option. Use [ROOM_UNCERTAIN_RESULTS.md](ROOM_UNCERTAIN_RESULTS.md) and its frozen verdict before considering promotion. Collision-free timeouts are failures.

The offline scan diagnostic is now implemented and exposes confirmed-motion and approaching-return triggers in scenes containing only static clutter. The next useful development step is to fix scan association and changing-face geometry using those retained negative controls, then measure missed occupants and detection delay on separate data before changing the planner/guard handoff or training again. Simulator truth must remain evaluator-only. Require the previous collision cases and a new untouched full-mission cohort afterward. Keep the existing coverage, physical clearance, deadlines and return gates.

## Scan-history follow-up

The `room_surface` tracker is implemented and its untouched static controls passed: zero false motion/approach triggers across 960 correlated scans. Two controlled Gazebo approaches avoided contact with >=0.20 m actual body clearance, while still exposing uncertified modeled bounds. These diagnostics do not qualify full missions. See [ROOM_SURFACE_RESULTS.md](ROOM_SURFACE_RESULTS.md) for the frozen mission verdict before considering promotion.

Use the recorded planner/guard disagreement around genuine moving bodies to make both components honor the same time-dependent uncertainty constraints. Preserve separate safety authority, static negative controls, forced approach exposure, collision/body-clearance gates and full search/return requirements. Do not spend another PPO training campaign compensating for inconsistent motion forecasts.

## Shared-forecast result — 3 December 2026

The planner and independent guard matched their recorded forecast bounds and risk accounting in all 20 frozen missions, but none qualified and two collided. See [ROOM_COHERENT_RESULTS.md](ROOM_COHERENT_RESULTS.md). Agreement alone does not establish safety.

The follow-up fixes measured evidence spilling onto nearby fixed clutter and adds full vertical/diagonal escape authority. Both native ceiling/floor disturbance regressions passed physical clearance, and the retained collision-scene replay avoided contact, but full search and return still failed. See [ROOM_ASSOCIATED_DEVELOPMENT.md](ROOM_ASSOCIATED_DEVELOPMENT.md). No model was promoted or retrained.

Next: make passage crossing and backup trajectories time-aware and recursively feasible under track-loss transitions. Preserve the 0.65 m command margin, actual 0.20 m body clearance, full room/search/return gates and independent safety authority. Use the captured infeasible-state and 3D escape regressions before another full qualification or PPO campaign.
