# Additional retreat programmes — 6 December 2026

**Local return improvement confirmed; v31 navigation remains unqualified (0/2 complete missions).** Six new programmes pass the unchanged independent admission checks at the previous blocker failure state. However, the complete updated missions still fail and exceed the compute budget. No model weights, safety requirements or working application defaults were promoted or changed.

## Implementation

`ReturnSynthesisAgent` inherits v30 lateral observation and the original mapped planner/guard. When a measured anchor exists and the guard requests retreat, or the inherited planner has no plan, it tries ten extra return proposals: nine position/velocity feedback gain pairs and one constant-input endpoint solution. All use the original 18 × 0.1 s horizon, the original speed cap and six zero-control braking steps. The endpoint solution assumes unclipped dynamics only to propose controls; the actual clipped model is always evaluated.

The planner checks the same normal/loss admission, retreat mask and observed-space coverage. Among admissible proposals it prefers smaller terminal anchor error with a small reserve preference. It falls back to the inherited planner if none pass. The independent frozen guard recomputes its own certificate for any submitted plan. New programme count is bounded at ten; only one selected plan is submitted, so the guard's programme budget is unchanged.

The new executive differs from frozen v22 only by the agent import and lateral/return telemetry. Mission arrival, coverage, beacon search, return, settling, collision, uncertainty, speed and compute gates are unchanged. No evaluator actor geometry, witness route or hypothetical future refuge becomes a measured anchor.

## Fixed-state counterfactual checks

Separate diagnostic runs execute the unchanged v30 policy and evaluate new programmes only after an original refusal, without substituting a command. Both diagnostic command sequences exactly reproduce their frozen v30 originals. Diagnostic timings are explicitly invalid for qualification.

| Original v30 failure | Extra programmes passing admission + retreat mask | Best extension bound among proposals | Smallest terminal anchor error |
|---|---:|---:|---:|
| Comparison, step 60 | 0/10 | 0.64026 m | 0.24950 m |
| Blocker, step 77 | 6/10 | 0.67341 m | 0.02986 m |

In the blocker state, the original selected programme had a 0.43356 m anchor error, outside the unchanged 0.30 m limit. New proposals can satisfy that endpoint limit and the 0.65 m return reserve simultaneously. The six passing indices are 1, 2, 4, 5, 8 and 9. This identifies a limitation of the original finite return library in that state; it does not prove complete navigation recovery.

In the comparison state, every new proposal remains below the unchanged 0.65 m reserve requirement. Reducing anchor error is insufficient there. These are finite-library results, not a proof over all possible controls. The counterfactual checks use the exact independent guard forecast, but **do not check the planner's historical observed-space map**; passing this diagnostic is therefore not a claim that the full planner or mission would accept and execute that programme.

## Actual updated CPU missions

| Seed | v30 steps | v31 steps | Certified executed extra-return first commands | Complete | Collision | Min body clearance | Max instrumented compute |
|---|---:|---:|---:|---|---|---:|---:|
| 44010000000 | 60 | 49 | 8 | No | No | 0.993917 m | 159.24 ms |
| 48010000000 | 77 | 93 | 9 | No | No | 0.984673 m | 182.69 ms |

All 17 counted first commands match the guard's executed command and have valid independent admission certificates. Both runs physically enter only room 0. Reference visibility coverage is [1.0, 0.4662, 0.0] and [1.0, 0.6491, 0.3289], including visibility through portals; it does not mean room inspection completion. Neither completes all search/return/settling requirements. These are policy-dependent trajectories on known development seeds, not held-out generalization trials.

At comparison step 49, the final selected programme has short normal/loss clearances 1.16983/1.08983 m and terminal speed 0.0962 m/s, but extension bound 0.63069 m, below the 0.65 m retreat reserve. The active anchor is present; endpoint error 0.25346 m is within 0.30 m. None of the ten extra proposals passes all checks at that tick.

At blocker step 93, three additional provisional uncertain tracks remain and no active anchor exists. The final selected programme has normal/loss short clearances 0.30941/0.22941 m and extension bound −0.25093 m, all below their relevant requirements. Extra anchor-return synthesis is inactive because there is no active anchor. Both first failed commands are retained in the traces.

The 100 ms instrumented compute sum includes planner, guard and fresh sensor acquisition, excludes some observation/executive/serialization work, and understates full-loop latency. Both runs fail that budget. Offline diagnostic timings are excluded from this table. No native Gazebo mission, real-drone flight, model training or fresh held-out trial is claimed.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/room_return_synthesis_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-return-synthesis/reproduction-comparison
```

Repeat with seed `48010000000` in another fresh directory. Failed mission exit status 1 is expected. Original ordinary runs are under `results/room-return-synthesis/{comparison,blocker}`; identity files record source, model and map hashes.

For fixed-v30 counterfactuals, substitute `scripts/diagnose_room_return_synthesis.py` and a fresh output directory. This uses v30 policy execution and never changes its commands. The recorded captures are `v30-counterfactual-comparison` and `v30-counterfactual-blocker`. Reproduce the derived summary using a fresh filename:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/analyze_room_return_synthesis.py \
  --results results/room-return-synthesis --output /tmp/room-return-synthesis-summary.json
```

The summary verifies equality with original frozen v30 command sequences. Undefined/nonfinite diagnostic values are represented as JSON null in the derived summary; original traces remain unchanged.

## Tests and preservation

Focused tests: **4 passed**. They verify bounded controls and the original braking suffix, better endpoint accuracy on a controlled return, exact endpoint prediction in the unclipped case, refusal when retained-unknown risk invalidates all candidates, and executive equivalence apart from import/telemetry. Full regression: **738 passed, 1 unchanged historical failure in 64.75 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`; no test was hidden or changed to pass.

Application checks found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 414 parent sources and the previous evidence chain. PPO weights, earlier failed tests and benchmark evidence remain unchanged. No installer or promotion was run.

## Next useful experiment

Test reserve-aware return endpoints within the **existing** 0.30 m anchor tolerance, rather than always aiming at the anchor centre. The comparison case shows why terminal accuracy alone is insufficient: a slightly offset endpoint might retain more clearance, but must still satisfy the same anchor, reserve, observed-space and independent guard checks. Evaluate candidates on the exact frozen failure snapshots first, then run complete development missions only if those checks improve. Do not count local repairs, longer failure traces or additional training as a qualified model.
