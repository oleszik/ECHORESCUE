# Probe visibility and responsive attention — 4 December 2026

**Status: targeting defect fixed; uncertainty recovery and v25 navigation remain unqualified.** No safety guard, model weight, clearance threshold, unknown-motion bound or working application default changed. The new visibility code is offline-only and never retires a risk. The previously rejected temporal classifier remains disconnected.

## What was implemented

A diagnostic runner captures raw v24/v25 scans, original owned source proofs, retained hypotheses, map registration, scan age and selected controls. It changes no frozen source files. Instrumented runs explicitly set `diagnostic_timing_valid=false`; they cannot supply timing qualification.

A separate visibility module distinguishes two questions:

1. Do later returns corroborate the original mapped source locations? Correspondences must use the same mapped box, lie within 0.12 m of each original location and pass the existing signed range thresholds. It never substitutes an unrelated nearby patch.
2. Do measurements exclude an entire possible-centre region? The diagnostic models solid spheres with declared radii and tests measured free **segments**, not infinite rays. Occluders stop free-space evidence. Max-range/dropout returns cannot certify free space. Range allowance, pose uncertainty and unknown motion during scan age reduce the valid free-space tube.

For a sphere radius `r`, the effective free-tube radius is `r − sqrt(3)*0.06 − 0.8*scan_age`. Valid free segments stop 0.10 m before the measured return. These are **declared bounded-error assumptions**, not proven bounds on the simulator's Gaussian noise. Rotation/extrinsic errors and real sensor detection physics are not certified by this test.

The sampled region mirrors the guard's horizontal half-box plus 0.8 m/s age expansion and 0.12 m source-coordinate padding, extruded over the world's full height. A Lipschitz grid-cover margin is required to exclude the whole region. A failed test can be conservative: this outer region does not enforce every original-return, shape or path-consistency constraint. A hole is **not proof that an actor consistent with the complete source history can reach it**.

The analyzer also reports nominal sampling holes, even after optimistically treating missing rays as free to 10 m and extending hit segments by the range allowance. This distinguishes geometric gaps from failure caused only by the chosen error bounds.

## Recorded targeting defect and fix

In the v24 capture of seed 44010000000, all six retained-risk snapshots concerned a patch near `[0.671, 8.559, 1.380]`. The probe burst was still aimed at an older source near `[0.680, 1.238, 1.352]`—**7.32 m away**. The cached source persisted even though a different unresolved risk was present.

The new `ResponsiveAttention` preempts its cached region when current recent uncertain risks exist and none is within 0.5 m of that target. It selects a current measured source and restarts the phase sweep. Nearby centroid jitter preserves the owned source, and an empty current risk list still allows the short original-source rescan used for between-beam re-observation. This association threshold affects **attention only**, not risk identity, motion bounds or retirement.

The v25 environment delegates to the frozen v24 pipeline. It preserves all baseline rays, independent extra-ray noise, timestamp-correct fusion, reset behavior and the 15-ray limit. Planner, collision checking and independent safety guard remain the frozen v22 implementations. The profile remains CPU-only.

## Visibility replay results

For the six retained-risk snapshots in the comparison case:

| Diagnostic | v24 | Responsive v25 |
|---|---:|---:|
| Probe target more than 1 m from retained hypothesis | 6/6 | 2/6 |
| All nine original surface locations supported | 3/6 | 6/6 |
| Supported original locations in the final retained snapshot | 6/9 | 9/9 |

The two remaining off-target snapshots use delayed scans acquired before retargeting; newer probe data were not injected into them. The diagnostic captures and ordinary runs reproduce the same command sequence.

Each profile has seven selected hypothesis snapshots: the six retained snapshots plus the terminal hypothesis. Testing radii **0, 0.01 and 0.25 m** gives **21 region comparisons per profile**. Neither baseline rays nor added probes exclude an entire region: **0/21 in both profiles**. Nominal holes remain in all 21 probe-region tests. For example, the first retained snapshot admits a nominal 0.25 m sphere location near `[0.487, 9.355, 3.25]` with 0.132 m margin to the tested exclusions. This is a geometric non-exclusion, not a historically source-consistent actor construction.

Even on a beam, the declared delay/pose allowance matters: for a 0.25 m sphere and 0.2 s-old scan, the effective free radius is negative (`0.25 − 0.104 − 0.16`). Static-map exclusions can still apply, but measured free rays alone cannot certify that sphere model under these assumptions. Thin-object coverage is more restrictive. No new clearance or retirement was granted.

## Physical counterexamples

The counterexample benchmark uses clean ray casting and checks nonpenetration of static solids. Actor geometry is evaluator-only.

- **Between beams:** a 3 × 2 × 20 cm obstacle from the earlier 0.4 m/s source sequence remains at `[6.95, 5.12, 2]` at 0.3 s. Baseline and current probe rays both miss it, while all **9/9** original surface locations match the map. A 0.01 m sphere at its centre remains unexcluded, with a nominal hole margin of **1.34 mm**.
- **Behind a mapped occluder:** a 0.5 m cube remains hidden behind a surveyed column. Again, both ray sets miss it and all **9/9** source surface locations match. Its inscribed 0.25 m sphere remains unexcluded, with **0.25 m** nominal hole margin. This is a current-visibility counterexample, not a reconstruction of an earlier source history.

Both are correctly refused by the visibility test. They demonstrate why complete source-surface support must not be used by itself to erase a moving-object hypothesis.

## Actual responsive-profile CPU missions

| Seed | Steps | Collision | Minimum body clearance | Maximum instrumented component sum | Complete mission |
|---|---:|---|---:|---:|---|
| 44010000000, beacon present | 75 | no | 0.994 m | 157.7 ms | no |
| 48010000000, beacon present | 52 | no | 0.991 m | 163.8 ms | no |

**0/2 complete missions.** Both reproduce launch decisions and map witnesses. Their commands are exactly equal to the corresponding v24 commands; better source sampling has not improved task behavior. Continuation admission, search/return-and-hold, encounter and timing gates remain failed. The first uncertified command remains visible in each audit.

The timing sum includes planner, guard and current fresh sensor acquisition. As in v24, it omits additional cached observation refreshes and executive/audit/serialization work, so it is a lower bound rather than full-loop timing. It already exceeds 100 ms. Diagnostic captures are excluded from this table. No native/Gazebo test or model-training result is claimed for v25.

## Tests and preservation

New focused suite: **12 passed**. It covers finite ray segments and occlusion, dropout rejection, uncertainty/delay shrinkage, map-solid exclusion, sparse-region refusal, stale/future-source rejection, a positive whole-region exclusion case, monotonicity when adding rays, both physical counterexamples, orphaned-target preemption, no-risk rescan retention and centroid jitter.

Full suite: **693 passed, 1 failed in 77.31 s**. The sole failure remains the historical `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. No prior tests were edited, skipped or marked expected-failure.

Earlier frozen source and evidence manifests remain unchanged. The application preservation audit was rerun. No experimental runtime or weights were promoted over the working application.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_probe_visibility.py tests/test_room_responsive_probe_sensor.py
.venv/bin/python scripts/benchmark_room_probe_visibility.py \
  --output /tmp/echorescue-probe-visibility-counterexamples.json
.venv/bin/python scripts/room_responsive_probe_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output /tmp/echorescue-responsive-probe
.venv/bin/python scripts/evaluate_room_responsive_probe.py \
  --results /tmp/echorescue-responsive-probe/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-responsive-probe/evaluation.json
.venv/bin/python scripts/analyze_room_probe_visibility.py \
  --results results/room-probe-visibility/responsive-capture/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --pitch .25 --output /tmp/echorescue-responsive-visibility.json
```

Use new output directories/files. Failed mission/evaluation commands intentionally exit 1. To generate another instrumented capture, substitute `scripts/room_responsive_probe_visibility_capture.py` for the responsive mission runner. Its timings are invalid for qualification. The original v24 capture runner is `scripts/room_probe_visibility_capture.py`. Raw captures, analysis, counterexamples and command comparisons are under `results/room-probe-visibility`.

## Next useful work

Construct **source-consistent** motion/body candidate regions from the owned returns and declared operating envelope, and test which candidates can be ruled out by the measured free segments and static solids. Keep small/occluded-object counterexamples and distinguish failure of an outer-bound proof from real actor presence. Independently validate the measurement-error and latency assumptions before any runtime recovery rule. More probe counts, more PPO training or another retreat margin cannot substitute for that evidence.
