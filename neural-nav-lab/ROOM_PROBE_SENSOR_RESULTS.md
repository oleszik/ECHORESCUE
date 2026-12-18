# Complementary LiDAR CPU profile — 4 December 2026

**Status: implemented and executed, but v24 navigation remains unqualified.** The added measurements improve conditional thin-obstacle sampling. They do not yet resolve the retained-uncertainty admission failure. No model weights, working application defaults or existing safety thresholds changed. This profile is CPU-only; no native Gazebo sensor integration or new native result is claimed.

## Implementation

`room_probe_sensor.py` installs an isolated observation wrapper around the original moving-room CPU environment. The full **1,666-ray** baseline (128 × 13 plus two vertical rays) remains first and in its original order. When a recent measured uncertain risk is available, a source-owned region receives **15 additional rays**: five azimuth columns × three elevations, cycling quarter-, half- and three-quarter-column offsets. The nearest eligible uncertain risk supplies the measured world-space target. The target is copied, held for at most 0.6 seconds from its source timestamp, and reprojected using measured position and orientation. Stale input and future-dated hypotheses cannot initiate probes. There is no actor-geometry fallback or runtime use of evaluator labels.

The original pipeline's random generator still produces exactly the baseline localization drift, range noise, dropouts and scan delays. A separate deterministic generator supplies extra-ray noise/dropouts. Fusion associates extra rays with their actual acquisition timestamp; delayed baseline scans cannot receive newer probe data. Repeated observations of one timestamp reuse its cached scan. Resets clear attention and preserve baseline-only launch sensing, including the original factory's internal reset observations.

The sensor adapter uses scene geometry only for ray casting, as the original simulated sensor does. Attention and the controller receive measured data. Both planner and independent guard remain the **frozen v22** implementations, including the declared surveyed static-map prior. The failed v23 continuity gate and rejected temporal noise classifier are not enabled. The point-mass plant, swept collision checks, resets, 0.8 m/s unknown-motion bound, map corroboration, raw-point hazards, braking and refuge gates are retained. The CPU runner explicitly rejects `--backend native`.

The new evaluator retains the original mission gates, checks the 1,666-ray minimum with optional 15-ray extension, and applies the **100 ms limit to instrumented planner + guard + current fresh sensor-acquisition time**. Allowing 1,681 rays corrects the baseline evaluator's exact-count assumption; it does not lower sensing density or hide a missing prefix.

## Noisy/delayed conditional sensor benchmark

The 512 paired thin-obstacle cases from the previous geometry experiment were replayed with the actual noisy/delayed sensor pipeline. A fixed observer receives a measured initial nine-ray source patch; its median supplies the uncertain source hint. The actor's future pose is never used for attention. This is **conditional on an available source patch**, not autonomous discovery or an end-to-end guard detection rate. The benchmark includes Gaussian range noise, 4% dropouts, localization bias/drift and delayed/repeated frames.

| Metric within 0.3 s after source | Baseline | Baseline + probes |
|---|---:|---:|
| Cases with an available valid actor return | 68/512 | 200/512 |
| Cases with a measured foreground warning | 38/512 | 128/512 |
| Baseline sampling/warning regressions | — | 0 |

All **2,048 returned scan samples** had exactly equal baseline prefixes, timestamps and baseline random states. Repeated delayed frames are included in this prefix count; they are not independent observations. Foreground-warning evaluation uses known nominal map ranges and true ray-hit attribution; it is not a claim that the full guard declared an actor. Some actors remain unseen or ambiguous.

Median / p95 timing components on this VM:

| Component | Median | p95 |
|---|---:|---:|
| Attention selection | 0.113 ms | 0.223 ms |
| Additional ray casting | 0.065 ms | 0.150 ms |
| Baseline pipeline | 0.093 ms | 0.182 ms |
| Fused pipeline | 0.103 ms | 0.217 ms |

These are separately measured components over all requests, including requests without probes. They are not a full sensor/control deadline qualification and exclude native transport. Raw results are in `experiments/room_probe_sensor_benchmark_1`.

## Matched room streams through the unchanged guards

Two existing development scenes, two fixed observer poses and static/occupied variants produced **480 scan samples** (60 per case). Both guards received paired baseline noise, drift and delays; candidate attention used only its own previous measured risk forecast. Actor paths and static geometry were confined to the sensor and evaluator.

- **480/480** baseline scan prefixes matched exactly.
- Probes were acquired on **172/480** requests.
- Both guards produced **116** evaluator-matched mover-warning snapshots; **zero matched-warning regressions** occurred.
- Both had **zero false holds in 120 eligible static samples**. Only the two first-room poses had at least 1.0 m true centre-to-static clearance. The middle-room static cases were not eligible for this false-hold metric.
- Guard observation plus zero-hold evaluation: baseline median/p95 **48.4/60.6 ms**; candidate **48.2/60.8 ms**. This small paired sample does not establish a speed change or a deadline guarantee.

Matched-warning overlap is a diagnostic proxy, not a confirmed actor identity or full avoidance guarantee. These correlated scan streams contain no moving drone or counterfactual flight. Per-case traces are in `experiments/room_probe_guard_benchmark_1`.

## Actual CPU mission runs

| Final v24 run | Steps | Collision | Minimum body clearance | Probe acquisition steps | Max sensor observation | Max planner + guard + sensor | Complete mission |
|---|---:|---|---:|---:|---:|---:|---|
| 44010000000, beacon present | 75 | no | 0.994 m | 22 | 6.98 ms | 169.3 ms | no |
| 48010000000, beacon present | 52 | no | 0.991 m | 23 | 7.45 ms | 160.0 ms | no |

**0/2 complete missions.** Both reproduce launch decisions and map/patch witnesses; neither completes the search, return-and-hold or required encounter. Continuation admission and the unchanged control deadline still fail. Runs stop after the first uncertified admission, and the final failed command remains in the audit. No-collision results are not passed missions.

The sensor-observation measurements include the original environment's observation/acoustic work; they are **not incremental probe overhead**. Additional same-timestamp observation refreshes and executive/audit/serialization work are not included in the component sum, so it is a lower bound rather than full-loop timing. It already exceeds 100 ms in both trials. The first run's commands exactly match all 75 baseline v22 commands. The second first differs at command 50 and stops at 52 rather than 51 steps. One additional step does not demonstrate navigation improvement. Functional comparisons and input fingerprints are saved under `results/room-probe/functional-comparison.json`.

An earlier 75-step prototype is retained under `results/room-probe/development-comparison`; its original sensor and executive sources are fingerprint-verified under `experiments/room_probe_prototype_1`. It precedes buffered-frame wrapping and attention-age fixes and is excluded from the two final-profile results.

## Tests and preservation

New focused suite: **8 passed**. It verifies baseline noise/delay/pose preservation with variable probe counts, owned measured targets, stale and future-input rejection, buffered pipeline wrapping, reset equivalence, duplicate-install rejection and absence of future probe data in delayed scans.

Full suite: **681 passed, 1 failed in 78.42 s**. The sole failure remains the historical `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. No prior tests were edited, skipped or marked expected-failure.

The working application preservation audit was rerun. Earlier source/evidence manifests remain unchanged. No experimental runtime or weights were promoted or installed over the existing application.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_probe_sensor.py
.venv/bin/python scripts/benchmark_room_probe_sensor.py \
  --paired-results experiments/room_lidar_phase_benchmark_1/results.json \
  --output /tmp/echorescue-probe-sensor --count 512
.venv/bin/python scripts/benchmark_room_probe_guard.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-probe-guard --frames 60
.venv/bin/python scripts/room_probe_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output /tmp/echorescue-probe-mission
.venv/bin/python scripts/evaluate_room_probe.py \
  --results /tmp/echorescue-probe-mission/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-probe-mission/evaluation.json
```

Use new output directories. Failed mission/evaluation commands intentionally exit 1. The guard-stream benchmark is a diagnostic acceptance check, not a flight qualification. Do not compare timing flights while running other CPU benchmarks or the test suite. Native/Gazebo operation remains unsupported for this new sensor profile.

## Next useful work

Test whether extra measurements cover the original held source patch and its possible motion region, rather than merely increasing return counts. Build an independently checked visibility/source-association diagnostic, including occluded and between-beam foreground objects, before allowing any uncertainty recovery. The rejected temporal classifier must stay disconnected. The measured navigation blocker remains risk admission, and the total compute budget also needs work; more PPO training or a native port alone would not resolve either. Keep the probes as an isolated sensing capability until those checks establish useful, safe behavior.
