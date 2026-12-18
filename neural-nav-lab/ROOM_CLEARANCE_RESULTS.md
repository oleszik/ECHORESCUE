# Clearance-weighted waypoint development — 5 December 2026

The new v26 route preference completed **0/2** known CPU development missions. Neither collided. It is rejected for promotion: a longer run in one case is not a completed search-and-return mission. PPO weights, independent guards, uncertainty limits, original mission/coverage/arrival requirements and the working application were preserved.

## Implementation

`ClearancePlanner` inherits the original measured-map timed planner. The parent resolves the unchanged arrival region; a second A* search to that same endpoint adds a soft inverse-square distance-transform penalty on proximity to blocked voxels. Static occupancy, floor-plan prior and measured free/occupied evidence are unchanged. No evaluator actor geometry or witness route is provided to planning. Independent command admission still makes the final decision. Existing waypoint lookahead and direct-goal shortcuts remain; this experiment tests a route preference, not full trajectory clearance optimization.

The executive is an exact copy of v22 except for the agent import. The CPU runner retains v25 responsive extra LiDAR sensing, frozen PPO and surveyed static map. The inherited probe wrapper's descriptive `selection` string describes v24; the actual responsive implementation and its hash are identified by the runner. This is a declared-map experiment, not evidence of sensor-only navigation.

## Actual results

| Development seed | Previous v25 steps | v26 steps | Complete | Collision | Minimum body clearance | Maximum instrumented compute sum |
|---|---:|---:|---|---|---:|---:|
| 44010000000 | 75 | 60 | No | No | 0.993917 m | 204.03 ms |
| 48010000000 | 52 | 84 | No | No | 0.991373 m | 182.05 ms |

Both stop at the first uncertified admission. Neither enters room 1 physically, completes all three rooms, or returns and settles successfully. Reference coverage was [1.0, 0.4662, 0.0] and [1.0, 0.5877, 0.1842], respectively. These values include visibility through portals, not completed room visits. Both exceed the 100 ms budget. The instrumented sum includes planner, guard and fresh sensor acquisition; it excludes some observation/executive/serialization work and is a lower bound, not end-to-end latency.

No new held-out seeds were consumed, no PPO training was started, and this result does not qualify a moving-room model. More PPO training alone does not resolve an independent guard refusing every available command.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/room_clearance_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-clearance/reproduction-comparison
```

Use seed `48010000000` and a fresh output directory for the second case. Exit status 1 is expected for a failed mission. Original results, identity hashes, every-step control traces and telemetry are under `results/room-clearance/{comparison,blocker}`. Reproduction timing depends on host load.

## Validation and preservation

Focused tests cover blocked-cell avoidance, unchanged endpoint, impossible arrival, immutable occupancy and exact executive equivalence apart from the agent import. All 3 pass. The full suite completed with 714 passed and 1 historical failure in 81.38 s. The executive equivalence test was added afterward and passes in the 3-test focused run. Both logs are archived alongside the run evidence. The previously frozen `test_startup_with_object_owned_structural_surface_stays_certified` remains a historical failure; it is not hidden or modified.

The application integration check passes; the working application retains its multi-drone default and old 20/20 static-room qualification. The seal verifies all 382 parent source hashes, previous evidence chains, and 135 frozen release inputs. No application installer or promotion was run.

## Next useful work

Compare the earliest guard-viability loss along both routes and choose a staging waypoint while a measured retreat anchor is still reachable. Require the candidate to retain a valid observation-pause/return certificate at each route transition. First test on these same development cases with unchanged safety and mission gates; only a complete, timely development result warrants new held-out trials or PPO retraining. The clearance-only preference should not be promoted.
