# Source-conditioned shadow admission — 5 December 2026

**Outcome: source-conditioned bounds did not open a new admissible route in the recorded failure.** The offline replay preserves compatible thin-body risks, raw collision points, mapped solids, cloud hazards and the 0.8 m/s motion bound. General unknown-shape mode reproduces the original controller. No flight guard, model weight or application default changed; no new mission or training success is claimed.

## Implementation and scope

The new shadow forecast can substitute only a verified **provisional suffix** of the forecast's risk list. Parent and confirmed tracks cannot be substituted, including a parent whose numeric centre/stamp happens to equal a provisional risk. Missing source evidence, an unresolved scan/map compatibility check, or an empty compatible shape set leaves the original risk in place.

Before replay, both selected source fits are recomputed from their original full scans. Owned rays/ranges must match exactly, stored covers must reproduce, and excluded-template certificates must replay successfully. Source geometry is used only when its matching hypothesis has actually appeared in the recorded stream. It never uses future scan values or invented refuge positions.

The general mode returns the original forecast unchanged. Conditional modes explicitly assume an **exhaustive library of two fixed rigid body types** (the large occupant and thin obstacle from the preceding source experiment). This is an additional operating-envelope assumption, not a result about arbitrary unknown shapes. Every compatible template remains represented. Excluded large templates are not replaced with “no object”; the compatible thin-body envelope remains.

For efficiency, each template's surviving centre-cell union is enclosed by an outer hull, expanded by its physical half-dimensions and current registration allowance. These hulls can over-approximate impossible placements and **need not be smaller than the historical proxy on every axis**. The forecast keeps planar projection, so it cannot invent a safe overflight. Source motion expands at 0.8 m/s, including the same additional 0.1 s of ageing on detection loss.

Two conditional loss models are reported separately:

- **Inherited loss floor:** keeps the original 0.50 m loss footprint floor.
- **Preserved source geometry:** keeps the verified source footprint with the original 0.30 m normal floor during loss. It retains all source envelopes and the additional 0.1 s age. This is an explicitly different evidence-retention assumption, **not an unchanged loss contract**. It is offline-only.

All original clearance, speed, braking, new-refuge and return-refuge thresholds remain unchanged. The separate admission implementation explicitly includes source envelopes; it is not installed into consumers that only understand the original track format.

## Recorded replay results

The 75-snapshot responsive-probe comparison capture was replayed on its fixed measured trajectory. It reproduces **75/75 original admission decisions and extension bounds**. Source-conditioned substitution is available in eight snapshots involving the two previously selected sources. Source selection was retrospective, and proof results are treated as available immediately after source arrival, ignoring their compute latency. This is therefore a selected-source diagnostic, not an online policy evaluation or counterfactual flight.

| Mode | Recorded programmes admitted | States with at least one candidate | Terminal extension reserve | Terminal admissible candidates |
|---|---:|---:|---:|---:|
| General unknown shape, original model | 74/75 | 74/75 | 0.173 m | 0 |
| Declared library, inherited loss floor | 74/75 | 74/75 | 0.056 m | 0 |
| Declared library, preserved source geometry | 73/75 | 74/75 | 0.056 m | 0 |

Each state checks the recorded programme, zero programme, available recorded backup and the existing candidate-generation algorithm, with the original work cap. Refuge histories contain only actually occupied measured positions that pass the corresponding model's reserve check. No candidate endpoint is inserted into history as a measured refuge.

Preserving source geometry improves some earlier extension bounds: at control 7 the recorded programme's reserve rises from **0.906 m to 1.112 m**. This does not improve the number of states with an available candidate or fix the terminal failure. One recorded programme changes eligibility under the alternate measured-refuge selection; other candidates remain available there.

At the terminal source, the fitted cover plus explicit measurement/registration uncertainty extends farther in one horizontal direction than the old hand-inflated proxy. Its resulting reserve is lower, not higher. More source information does not automatically produce a more permissive certificate. Neither conditional mode retires the compatible thin-body possibility.

## Optimistic single-body diagnostic

To check whether outer-hull coarseness or unrelated hazards explain the failure, a separate diagnostic searches for one **partial source-compatible thin-body explanation** and then ignores every other hazard, raw collision point and world-clearance condition.

The selected body has half-dimensions `[0.015, 0.01, 0.10]` m and centre `[2.94472, 1.71579, 1.96602]` m at source stamp 7.3 s. It can explain an original owned return without violating the tested source free/static constraints. This is not a reconstruction of a complete alternative scene or a claim that the body actually exists.

The bound permits exact Euclidean **3D** body translation at 0.8 m/s. Drone endpoints at 2.4 s are enclosed by relaxing the command sphere to independent component caps, retaining the mandatory braking steps and enlarging the reachable box for current pose uncertainty. A 115,248-point covering grid plus its **0.03446 m** Lipschitz cover bounds the best positive new-refuge clearance by **0.87348 m**, below the unchanged **1.0 m** requirement. The corresponding loss-age bound is 0.79348 m. No measured refuge is active at this terminal state.

A separate validator recomputes the original source explanation, endpoint box, grid and upper bound using unsigned box distance. It also checks a conservative swept outer box for straight body translations toward all endpoint locations; that box intersects **zero mapped static solids**. These checks do not establish a fully consistent scene with every other object, nor an executed adversarial trajectory. They show that the retained partial-source uncertainty is enough to defeat new-refuge admission in this diagnostic even without the full hull or other hazards.

**This result concerns the recorded terminal state, not all earlier policies or physical impossibility of the mission.** Earlier waypoint choices could avoid reaching that state; this replay does not test them. More final-state candidate samples alone cannot overcome the demonstrated 1.0 m bound under this model.

## Bound-preservation checks

A separate sampled geometry check uses source-fitted covers for both body types and 10,000 random query/motion cases per type. Both loss variants are evaluated on the same samples: **40,000 paired mode evaluations**. Velocities obey the 0.8 m/s norm limit, and current pose errors lie within the declared component bounds. Future translations deliberately ignore path obstacles, testing a larger family than physical room motion.

There were **zero normal lower-bound violations, zero loss lower-bound violations and zero cases where loss became less conservative** relative to the sampled exact moving-box clearances. This is a geometry consistency test, not a flight safety probability or universal proof. It does not validate the original bounded-error assumptions against Gaussian tails or establish that the two-template library covers general unknown objects.

## Tests and preservation

New focused suite: **10 passed**. It checks exact general-mode fallback, provisional-suffix identity, duplicate-parent protection, confirmed-track protection, unchanged raw/hazard data, retained thin-body constraints, source ageing on loss, separate footprint-floor controls, rejection of empty source substitution and future-source rejection.

Full suite: **712 passed, 1 failed in 82.29 s**. The sole failure remains the historical `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. No prior tests were edited, skipped or marked expected-failure.

The working application preservation audit was rerun. Earlier source/evidence manifests, existing weights and mission defaults remain unchanged. No new flight/world qualification seed, native simulation or PPO training run was used.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_source_shadow.py
.venv/bin/python scripts/replay_room_source_shadow.py \
  --capture results/room-probe-visibility/responsive-capture/mission-results.json \
  --source-analysis results/room-source-consistency/recorded-comparison.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-source-shadow.json
.venv/bin/python scripts/diagnose_room_source_witness.py \
  --capture results/room-probe-visibility/responsive-capture/mission-results.json \
  --source-analysis results/room-source-consistency/recorded-comparison.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --pitch .04 --output /tmp/echorescue-source-witness.json
.venv/bin/python scripts/validate_room_source_witness.py \
  --capture results/room-probe-visibility/responsive-capture/mission-results.json \
  --bound /tmp/echorescue-source-witness.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --pitch .04 --output /tmp/echorescue-source-witness-validation.json
.venv/bin/python scripts/benchmark_room_source_shadow_bounds.py \
  --samples 10000 --seed 2026120503 --output /tmp/echorescue-source-bound-checks.json
```

Use fresh output files. These are offline checks; a tool completing successfully does not mean a mission passed. Raw replay results, bound calculations and validation are under `results/room-source-shadow`.

## Next useful work

Test **earlier mission-level waypoint choices** that avoid the demonstrated uncertifiable state, using the existing independent guard and the same coverage, beacon-search and return requirements. Prefer safe inspection viewpoints over repeatedly driving toward a late-state dead end. Keep the general unknown-shape model unchanged; do not erase thin-body ambiguity or lower the reserve threshold to make this replay pass. A successful alternative trajectory must be executed and audited before any model promotion.
