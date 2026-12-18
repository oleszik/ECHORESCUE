# Reserve-aware return endpoints — 6 December 2026

**Local reserve improvement confirmed; v32 navigation remains unqualified (0/2 complete missions).** Returning to an offset point inside the original anchor tolerance increases the best admitted reserve in one recorded failure state from 0.67341 m to 0.75814 m. Complete updated missions still fail, without collisions, and exceed the compute budget. No model or runtime was promoted.

## Implementation

The new return library retains all ten v31 centre-targeted programmes exactly. It adds 78 constant-input proposals toward targets offset from the measured anchor by 0.10, 0.20 or 0.29 m along 26 normalized lattice directions. These target offsets lie within the **existing** 0.30 m return-arrival tolerance. Actual clipped-dynamics endpoints are still checked by the original admission function; a target within tolerance does not itself grant admission.

All 88 programmes use the original 18 × 0.1 s horizon, inherited speed cap and six zero-control braking steps. The endpoint calculation uses unclipped dynamics only to propose commands; evaluation uses actual clipped dynamics. Selection prefers reserve headroom, capped at 1.3 m in its preference score, with a small endpoint-error penalty. These are planner preferences, not new safety limits.

The planner retains the admission, retreat-mask and observed-space checks. Only one selected programme is submitted to the unchanged independent mapped guard, so the guard's programme budget is unchanged. The additional library is considered only when an active measured anchor exists and retreat is requested or the inherited planner has no plan. No candidate point is invented as a measured anchor. Original lateral observation and responsive 15-ray sensing are retained.

The executive differs from frozen v22 only by the agent import and lateral/return telemetry. Mission arrival, trusted coverage, beacon search, return, settling, collision, uncertainty, geofence, speed and compute requirements remain unchanged. No evaluator actor boxes or witness routes enter planning.

## Exact-state counterfactual checks

Separate diagnostic runs execute the unchanged v30 policy and evaluate new plans only after its original refusal. Both diagnostic command sequences exactly reproduce the frozen v30 originals. No diagnostic proposal replaces an executed command; diagnostic timing is invalid for qualification.

| Original v30 failure | v31 centre library | v32 region library | Best admitted v32 extension bound |
|---|---:|---:|---:|
| Comparison, step 60 | 0/10 admitted | 0/88 admitted | None |
| Blocker, step 77 | 6/10 admitted | 40/88 admitted | 0.75814 m |

For the blocker state, the previous best admitted reserve was 0.67341 m. The new best has endpoint-to-anchor error 0.24448 m, within 0.30 m, and meets the unchanged 0.65 m return reserve. This confirms that choosing endpoint clearance rather than always aiming at the anchor centre can improve a local certificate.

In the comparison state, the maximum reserve across all 88 proposals is 0.64151 m, still below 0.65 m. This finite set did not repair that refusal; it is not a continuous-control impossibility proof.

Counterfactuals check the exact independent guard forecast, admission and retreat mask, but **do not check the planner's historical observed-space map**. Passing this diagnostic is therefore not a claim that the full planner or mission would accept and execute that programme. Forty passing sampled plans are not forty independent scenarios. The improved blocker reserve justified trying the complete candidate; no fresh held-out seeds were used.

## Actual updated CPU missions

| Seed | v31 steps | v32 steps | Certified executed extra-return first commands | Complete | Collision | Min body clearance | Max instrumented compute |
|---|---:|---:|---:|---|---|---:|---:|
| 44010000000 | 49 | 62 | 8 | No | No | 0.993917 m | 157.17 ms |
| 48010000000 | 93 | 78 | 4 | No | No | 0.984673 m | 176.08 ms |

All 12 counted first commands match the independent guard's executed command and have valid admission certificates. Both missions physically enter only room 0. Reference visibility coverage is [1.0, 0.6090, 0.2632] and [1.0, 0.6491, 0.2895], including visibility through portals; it does not mean room inspection completion. Neither completes all search/return/settling requirements. Longer survival in one policy-dependent development trace is not general navigation success.

At comparison step 62, no active anchor remains. The final selected programme has normal/loss short-rollout clearances 0.57072/0.56799 m and extension bound 0.10907 m, below the relevant requirements. At blocker step 78, no active anchor remains; short normal/loss clearances are 0.67923/0.59923 m and extension bound 0.13414 m. Terminal speeds are below 0.15 m/s, but that is insufficient. Region-return synthesis is inactive at these final ticks because no active anchor exists. Original uncertified final commands remain visible in the traces.

Both runs fail the 100 ms instrumented compute budget. The sum includes planner, guard and fresh sensor acquisition, excludes some observation/executive/serialization work, and understates full-loop latency. Diagnostic timing is excluded. No native Gazebo mission, real-drone flight, model training or fresh held-out navigation trial is claimed.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/diagnose_room_return_region.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-return-region/reproduction-counterfactual
```

This executes v30 and only measures the counterfactuals. For an actual v32 mission, use `scripts/room_return_region_mission.py` and a fresh output directory. Repeat each with seed `48010000000` in another fresh directory. Failed mission exit status 1 is expected. Recorded ordinary runs are under `results/room-return-region/{comparison,blocker}`; fixed-state captures are under `v30-counterfactual-{comparison,blocker}`. Identity files and evidence manifests record source, model and map hashes.

Reproduce the derived summary and original-command equality check using a fresh filename:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/analyze_room_return_region.py \
  --results results/room-return-region --output /tmp/room-return-region-summary.json
```

Undefined/nonfinite values are represented as JSON null in the derived summary; original traces remain unchanged.

## Tests and preservation

Focused tests: **4 passed**. They verify bitwise retention of the old ten programmes, bounded controls and braking suffix, intended offsets inside the original tolerance under unclipped dynamics, retained-unknown rejection and exact executive equivalence apart from import/telemetry. Full regression: **742 passed, 1 unchanged historical failure in 64.89 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`. Results are archived in `results/room-return-region/full-tests.log`.

The application preservation audit found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 421 parent sources and the previous evidence chain. PPO weights, earlier failed tests and benchmark evidence remain unchanged. No installer or promotion was run.

## Next useful work

Check return feasibility at the earliest anchor-loss frame before adding further planner complexity. Compute an optimistic reachable-region bound using the same dynamics, cap, horizon and anchor tolerance, then compare it with the unchanged reserve requirement. This should distinguish a sampling limitation from a state that cannot satisfy the declared guard model. The absence of an active anchor at both new final failures means endpoint selection alone cannot repair those states. No further PPO training or fresh held-out missions are justified by the current results.
