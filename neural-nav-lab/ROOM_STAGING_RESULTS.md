# Earlier staging and pause-reserve experiments — 5 December 2026

Neither development candidate completed either known CPU mission: **v27 0/2; v28 0/2**. All four runs avoided collision, but all stopped at their first uncertified admission. Neither candidate is suitable for promotion. Longer survival in one development case is not search-and-return success.

## Changes tested

The v27 agent inherits the v26 clearance-weighted route and v25 responsive extra LiDAR sensing. It evaluates the existing candidate programmes, then evaluates a counterfactual first command followed by braking. It prefers route-following candidates whose braking and endpoint reserve both exceed 1.15 m. If none do, it prefers the largest minimum of these reserves among already admissible programmes. This 1.15 m value is a planner preference; it neither grants admission nor changes any independent guard threshold. Observed-space checks and the inherited retreat mask are retained. The currently admissible observation pause remains unchanged in v27.

The first v27 case failed at step 11. Its pause reserve declined from 1.264 m at step 5 to 0.670 m at step 10. The next frame left no active measured anchor, and its selected programme's extension bound was 0.664 m: below the 1.0 m requirement for a new refuge. An admissible brake at the current tick did not guarantee continued admission at the next tick.

The separate v28 profile removes only the planner's unconditional preference for that inherited pause. An observation request may be superseded by a better-reserved already admissible programme. It uses the same unchanged independent guard. Its pause witness retains the inherited request/admissibility status; `pause_brake_executed` and the selected control plan identify what was actually executed.

Both executives are exact copies of the frozen v22 mission except for the agent import. No coverage, goal-arrival, search, beacon, return, settling, collision or deadline requirement was changed. Planning receives measured sensing and the declared surveyed static prior, never evaluator actor boxes or witness routes. The PPO is unchanged. The inherited sensor description string describes v24, but the runner and sensor hash identify the actual v25 responsive sensor.

## Measured results

| Profile | Seed | Steps before failure | Completed | Collision | Min body clearance | Max instrumented compute |
|---|---|---:|---|---|---:|---:|
| v27, preserve pause | 44010000000 | 11 | No | No | 0.990469 m | 243.04 ms |
| v27, preserve pause | 48010000000 | 127 | No | No | 0.991373 m | 305.25 ms |
| v28, reselect pause | 44010000000 | 49 | No | No | 0.990469 m | 226.89 ms |
| v28, reselect pause | 48010000000 | 57 | No | No | 0.991373 m | 273.85 ms |

For comparison, v25 stopped at 75/52 steps and v26 at 60/84 steps on these same seeds. These are development comparisons with policy-dependent trajectories and different observations, not independent generalization trials. No fresh held-out seeds were used.

All four new runs physically entered only room 0. None completed all room inspections or returned and settled. All exceed the 100 ms budget. The instrumented compute sum includes planner, guard and fresh sensor acquisition, excludes some observation/executive/serialization work, and therefore understates end-to-end latency. Duplicate planner evaluations contribute additional overhead; optimizing them would not fix the failed admission requirement.

At every final failed tick, the selected programme's original 1.8 s normal/loss clearance was above 0.65 m and terminal speed below 0.15 m/s. All four lacked an active measured refuge anchor; the 2.4 s extension bounds were respectively 0.6641, 0.2880, 0.3756 and 0.4095 m, below the unchanged 1.0 m new-refuge requirement. These describe selected programmes, not an exhaustive continuous-control impossibility proof. Independent admission rejected its finite checked batch. The common remaining blocker is future refuge admission under uncertain returns, not evidence that the short rollout collided.

Machine-readable summaries and complete traces are in `results/room-staging/comparison-summary.json` and the four mission directories. Failed final commands are retained. No training, application installation or model promotion occurred.

## Reproduction

From `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/room_staging_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-staging/reproduction-v27
```

For v28 use `scripts/room_pause_reserve_mission.py` and a fresh output directory. Repeat each with seed `48010000000` in another fresh directory. Failed mission exit status 1 is expected. Identity files record source, model and map hashes; timings depend on local host load.

## Validation and preservation

New focused tests verify both-reserve preference, retention of route preference when reserve is available, inability to promote rejected candidates, the no-admissible-candidate result, and exact mission executive equivalence apart from the agent import. The full suite completed with **722 passed and 1 unchanged historical failure** in 87.22 s; the failure is `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`. Full results are archived in `results/room-staging/full-tests.log`.

The application preservation check reports no unexpected changes and verifies 135 release inputs. Direct checks confirm the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 387 parent source hashes and all previous frozen evidence. Original failing test evidence and previous results remain unchanged.

## Next useful step

Do not promote these planners or spend more PPO training on this unresolved guard condition. Reconstruct the sensor-source frames immediately preceding anchor loss, and test a scan-consistent static-surface versus moving-body estimator on the same development cases. The preceding offline source-shadow experiment already showed that simply reinterpreting one ambiguous source was insufficient; this needs additional temporal or viewpoint evidence. It must retain the full unknown-body envelope whenever both explanations remain possible. A useful candidate must improve complete search-and-return results while meeting the existing reserve and 100 ms requirements; a longer failure trace is insufficient.
