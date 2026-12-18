# Earliest anchor-loss reachability audit — 6 December 2026

**Both recorded v32 end states rule out every programme allowed by the current admission model, not just the sampled return library.** At the first anchor loss, optimistic new-refuge reserve upper bounds are 0.10907 m and 0.39680 m, below the unchanged 1.0 m requirement. No active anchor remains for the return branch. This is a measured-state guard-model exclusion, **not physical collision inevitability or a global mission impossibility claim**.

No new policy or model was trained, installed or promoted. The diagnostic executions reproduce the original v32 commands exactly. The moving-room model remains unqualified.

## What was implemented

A separate offline module constructs conservative reachable outer boxes under the frozen discrete dynamics. It covers any first twelve commands bounded by the current speed cap, followed by the required six-step braking suffix and six additional zero-control reserve steps. Command-norm constraints are relaxed to independent per-axis bounds, admitting more controls than the real guard. Validation tolerances are included: first-step bounds use `cap + 1e-10`, suffix controls allow ±1e-10, and extension controls are zero.

The component velocity update `v + 0.1*clip((1.5*u-v)/0.35, -acceleration, acceleration)` is monotone in both `v` and `u`. Its velocity derivative is either 1 or `1 − 0.1/0.35`, both nonnegative. Propagating component extrema therefore encloses the actual clipped dynamics. At 1.8 s the bound intersects the terminal-velocity component limits ±0.15 m/s, a relaxation of the norm limit. For an active-anchor return it also intersects the original endpoint sphere's outer box, `anchor ±0.30 m`. Position/velocity correlations are discarded, increasing optimism.

For each individual normal/loss risk and each reserve time 1.9–2.4 s, the code maximizes that risk's clearance over the reachable box. Clearance is nondecreasing in each absolute coordinate difference from the expanded risk box, so its maximum is attained at a corner. It then takes the minimum of these separate maxima. It does **not** maximize the minimum of all risks using corners; that could miss an interior optimum and give an unsound bound. Geofence faces provide additional valid upper bounds.

Raw points, static-map solids, cloud hazards, observed-space restrictions, retreat-direction constraints and short-rollout collision checks are omitted. Omitting these can only enlarge the feasible region or increase clearance. Consequently:

- A new-refuge reserve upper bound below 1.0 m rules out that branch for every permitted programme from this measured state.
- An active-anchor return is ruled out if its relaxed endpoint region is empty or its reserve upper bound is below 0.65 m. Without an active anchor, the existing admission function has no return branch.
- A bound above a threshold establishes **no feasibility**. It may be loose and ignores multiple constraints.

Calculations use floating point with 1e-8 outward padding per propagation step and a 1e-6 exclusion margin. This is an analytical model-based bound supported by numerical tests, not a formally machine-verified interval proof. It conditions on the guard's estimated state and risk model, not unknown real-world pose or object truth.

## Actual audit results

| Development seed | First anchor loss | Previous tick | New-refuge reserve upper bound at loss | Required | All current admission branches ruled out |
|---|---:|---|---:|---:|---|
| 44010000000 | step 62 | Certified; active anchor | 0.10907 m | 1.0 m | Yes |
| 48010000000 | step 78 | Certified; active anchor | 0.39680 m | 1.0 m | Yes |

These are also the first ticks where this bound excludes both branches. The diagnostic captures 62 + 78 = **140 independent guard observations**, and offline replay recomputes every assessment exactly. All diagnostic command sequences match their original v32 traces. There are **zero exclusions at certified executed ticks**. Both original missions failed without collision; diagnostic timing is invalid for performance qualification.

In the comparison case, the risk count increases from 0 to 1. The previous new-refuge upper bound is 2.79491 m, which is an inconclusive optimistic bound, not a safety certificate. At loss the bounding detection-loss source is centred near [3.05089, 1.28447, 2.06824] m. Its base source age is 0.20 s; the unchanged loss model adds its extra 0.10 s reserve. The witness is at the 2.4 s extension endpoint.

In the blocker case, the risk count increases from 1 to 2. The previous optimistic upper bound is 1.51762 m. The bounding detection-loss source is centred near [3.17504, 1.07396, 1.98857] m. Its base source age is zero, so scan latency alone is not the common explanation for both cases. The witness is again at 2.4 s. These are measured risk centres; this audit does not classify the sources as actual movers or sensor/map artefacts.

### Why no active retreat anchor remains

| Case | Stored visited refuges | Within 1 m | Reserve at least 0.65 m | Satisfy both existing anchor-selection checks |
|---|---:|---:|---:|---:|
| Comparison | 17 | 7 | 5 | 0 |
| Blocker | 21 | 8 | 7 | 0 |

Some stored positions remain protected but are outside the current 1 m anchor-selection distance. Nearby stored positions fail the reserve check. Thus “no active anchor” does not mean every historical refuge is unsafe. The exclusion concerns the unchanged current admission branches and horizon, including the existing anchor-selection policy; it does not prove that a different earlier route or a different declared operating contract could never work.

## Implication

More gain choices, endpoint offsets or PPO proposals **cannot repair these exact end states** while retaining this guard model and programme contract. Earlier intervention or better justified source evidence is required. The audit does not establish that the immediately preceding action alone caused the failure, that a particular earlier intervention would succeed, or that collision was unavoidable. A newly admitted programme at an earlier tick is a finite-horizon certificate, not an invariant guarantee against every later sensor update.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/capture_room_anchor_reachability.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-anchor-reachability/reproduction-comparison
```

Repeat with seed `48010000000` in a fresh directory. Failed original mission exit status 1 is expected. Captures contain measured risk snapshots, refuge histories, original plans, bounds and their limiting witnesses. Source hashes are recorded. The capture patches only the separate diagnostic process; the frozen application and policy sources are not edited.

Reproduce the recorded bound calculations without simulation or commands:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/replay_room_anchor_reachability.py \
  --results results/room-anchor-reachability --output /tmp/room-anchor-reachability-summary.json
```

The replay reconstructs the included risk model from minimal snapshots, checks every bound, aligns observation numbers with control traces, compares original commands and rejects any exclusion that contradicts a certified executed tick. It does not need the omitted map/cloud geometry to recompute an optimistic bound. No native Gazebo flight, new trained model, fresh held-out navigation trial or valid control-timing result is claimed.

## Validation and preservation

Focused tests: **5 passed**. They cover containment of 2,000 random norm-bounded clipped-dynamics trajectories, dominance over 500 sampled programme reserves, endpoint-region emptiness, a protected-unknown exclusion case, invalid inputs and the distinction between an inconclusive positive bound and feasibility. Full regression: **747 passed, 1 unchanged historical failure in 65.52 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`; no test was hidden or changed to pass.

The application preservation audit found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 428 parent sources and the previous evidence chain. PPO weights, earlier failed tests and benchmark evidence remain unchanged. No installer, runtime promotion or training was run.

## Next useful work

Move the investigation upstream: capture the bounding source's first raw returns and test whether a recoverable observation/retreat decision can be made before that source enters the guard as an uncertain body. Compare any proposed source estimator with genuine thin moving-body controls; matching a mapped surface alone cannot erase a possible mover. The fresh-source blocker case means reducing delay alone is insufficient. Do not spend more PPO training or expand the terminal return library on these already-excluded states.
