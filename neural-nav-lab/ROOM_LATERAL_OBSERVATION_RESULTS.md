# Guarded lateral observation — 6 December 2026

**v30 remains unqualified: 0/2 complete CPU development missions.** Both executed certified lateral observation proposals without collisions, but neither completed search-and-return and both exceeded the 100 ms compute requirement. The working application, PPO weights, independent guards and earlier evidence were preserved. No promotion or training was run.

## Implementation

`LateralAgent` inherits the original mapped v22 planner and v25 responsive 15-ray sensing. An inherited bounded observation request can propose either of two targets 0.14 m perpendicular to the horizontal direction toward the nearest visible measured uncertain source. It holds the chosen side during the original 1.2 s observation window. No evaluator actor identity, boxes or witness route enters the planner.

Each target produces an 18-step programme: feedback control for 12 steps, capped at 0.2 command units or the inherited cap, followed by six zero-control braking steps. The planner checks original normal/detection-loss admission, the retreat mask and observed-space coverage. If neither target is admissible, it falls back to the original pause/route planner. The frozen independent mapped guard separately recomputes admission and can replace or reject the submitted programme. The manoeuvre does not itself retire risks, enlarge an uncertainty envelope, change a threshold, or grant goal/coverage/search completion.

The executive is an exact copy of v22 except for the agent import and a new `lateral_observation` trace field. The latter records request, origin, target, measured displacement, candidate count and first proposed command. All original mission gates remain intact. Degenerate horizontal source bearings generate no lateral target.

## Actual missions

| Seed | v25 steps | v30 steps | Certified executed lateral first commands | Max estimated episode displacement | Collision | Min body clearance | Max instrumented compute |
|---|---:|---:|---:|---:|---|---:|---:|
| 44010000000 | 75 | 60 | 9 | 0.1209 m | No | 0.993917 m | 205.88 ms |
| 48010000000 | 52 | 77 | 24 | 0.1306 m | No | 0.984673 m | 157.14 ms |

Every counted first command matched the independent guard's executed command and had a valid admission certificate. Each run also had four requested ticks where lateral proposals were inadmissible and fallback was used. The recorded displacement is from estimated positions relative to the episode origin; localization error contributes, so these numbers are not exact physical parallax or proof that the full 14 cm target was reached.

Both physically entered only room 0. Reference visibility coverage was [1.0, 0.4586, 0.0] and [1.0, 0.6491, 0.2895]; seeing through portals is not completed room inspection. Neither completed all room searches, return or settling. These are policy-dependent trajectories on known development seeds, not held-out generalization trials. The 100 ms instrumented compute sum includes planner, guard and fresh sensor acquisition but omits some observation/executive/serialization work; it understates full-loop latency.

### Final independent refusals

- Comparison: normal/loss short-rollout clearances 1.1808/1.1008 m and terminal speed 0.0962 m/s passed their limits. An active anchor existed, but the selected programme's extension bound was **0.64166 m**, below the unchanged 0.65 m return reserve. Endpoint-to-anchor error was 0.25744 m, within the 0.30 m limit. The extension also failed the 1.0 m new-refuge requirement.
- Blocker: short-rollout normal/loss clearance 1.23695 m and terminal speed 0.0977 m/s passed. The extension bound was **0.77923 m**, sufficient for return reserve, but endpoint-to-anchor error was **0.43356 m**, beyond the 0.30 m return limit. It also failed the 1.0 m new-refuge requirement.

Both final commands remain visible as uncertified in the traces. These are selected finite-batch programme outcomes, not an exhaustive continuous-control impossibility proof. This experiment shows that admitted lateral motion is possible; it does not show that the extra viewpoint resolves the moving-room mission blocker.

## Occluded-body rejection control

A separate offline control places a real 3 × 2 × 20 cm body behind a mapped column. Clean baseline ray casting sees no body at the start or either lateral target. A protected retained uncertain-risk input is supplied to the unchanged admission function with the original 0.8 m/s unknown-motion bound and no active refuge anchor. Both programmes are rejected; each has a 0.45 m extension bound, below the 1.0 m new-refuge requirement. The risk remains present.

This control verifies rejection for a known protected input; it is not a complete sensor/tracker mission and does not claim that a previously unseen occluded body was detected. It demonstrates that viewpoint motion cannot, by itself, erase that retained uncertainty.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/room_lateral_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-lateral/reproduction-comparison
```

Repeat with seed `48010000000` in a fresh output directory. Failed mission exit status 1 is expected. Identity files record model, map, sensor, executive, planner and guard hashes. Original results and control traces are under `results/room-lateral/{comparison,blocker}`. Reproduce the summary and rejection control using a new output file:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/analyze_room_lateral_results.py \
  --results results/room-lateral --output /tmp/room-lateral-summary.json
```

No new native Gazebo mission, real-drone flight, model training or held-out navigation trial is claimed.

## Validation and preservation

Focused tests: **4 passed**. They verify perpendicular 14 cm targets, degenerate-source refusal, programme speed cap and six-step braking suffix, unobstructed admission, retained-unknown rejection, and exact mission executive equivalence apart from the import and telemetry field. Full regression: **734 passed, 1 unchanged historical failure in 69.79 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`. Results are archived in `results/room-lateral/full-tests.log`.

The application preservation audit found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 408 parent sources and the previous evidence chain. Historical failing tests and earlier benchmarks remain unchanged.

## Next useful work

Audit whether better return-programme synthesis can satisfy the existing active-anchor endpoint constraint before new uncertain returns arrive. In particular, distinguish a limitation of the current feedback-return library from a genuinely unreachable protected anchor. Test any improved backup against unchanged collision, detection-loss, reserve, observed-space and compute requirements on these development cases. More lateral motion or PPO training is not justified as an improvement until a complete timely search-and-return mission succeeds.
