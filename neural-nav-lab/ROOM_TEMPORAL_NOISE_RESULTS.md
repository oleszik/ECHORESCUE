# Temporal noise and complementary sensing — 4 December 2026

**Outcome: temporal classifier rejected for runtime risk retirement.** An offline complementary-LiDAR experiment improves re-observation coverage, but is not a qualified sensor/controller or trained model. No PPO weights, working application defaults, installed runtime or flight safety rules changed. No new flight/world qualification seeds were used.

## Implementation and protocol

The new diagnostic classifier retains the strict original-patch rule. A mismatching source can receive additional statistical support only after three distinct later scans over at least 0.3 seconds, while the original hypothesis is retained, the map remains validated and no motion latch exists. It checks per-source-location temporal medians and the latest foreground residuals. Missing original-surface correspondences, repeated timestamps, stale windows, deep foreground residuals and current visible sources block the extra support. The original source patch is never replaced with an unrelated current patch.

The classifier is **not imported by any flight shield or mission executive**. A supported output means statistical noise consistency, not a certified absence of a movable object. The gate for runtime integration requires zero additional actor-hypothesis retirements in the benchmark and rejection of the physical beam-alias counterexample. It fails both conditions.

The residual benchmark uses 10,000 four-frame, nine-point sequences per case. Gaussian range noise has standard deviation 0.025 m, plus a shared-per-frame 0.008 m synthetic registration residual. These are declared test distributions, not a fitted or absolutely bounded error model. Future-dropout cases use 4% missing correspondences. Noise draws are paired across scenarios; per-case confidence intervals are saved, and the scenarios must not be pooled into a deployment error rate. Actor-active labels enter only the evaluator, never the classifier. Residual scenarios are stress tests, not full physical Gazebo worlds.

The first run used seed `2026120401`. The classifier and evaluation sources were then pinned in `experiments/room_temporal_noise_validation_1/protocol.json` before the second residual-validation seed `2026120403` ran. No thresholds changed between those runs. Each run evaluated 80,000 case sequences, with paired noise across its eight cases.

## Classifier results

Each row has 10,000 sequences. Static rows report false alarms; actor rows report foreground hypotheses incorrectly classified as map-supported. These are **patch-classification errors**, not measured collisions or mission outcomes.

| Case | Development strict → temporal | Validation strict → temporal | Additional actor retirements, development / validation |
|---|---:|---:|---:|
| Static, no dropout | 9.31% → 3.52% | 8.79% → 3.02% | — |
| Static, future dropout | 9.31% → 7.24% | 8.79% → 6.91% | — |
| All nine rays, foreground 50 cm | 0 → 0 | 0 → 0 | 0 / 0 |
| All nine rays, foreground 15 cm | 0 → 0 | 0 → 0 | 0 / 0 |
| All nine rays, foreground 8 cm | 0 → 0 | 0.02% → 0.02% | 0 / 0 |
| One foreground ray at 8 cm | 21.04% → 21.15% | 21.31% → 21.38% | 11 / 7 |
| Foreground ray intermittently visible | 21.04% → 29.83% | 21.31% → 30.75% | 879 / 944 |
| Foreground object occluded after source | 21.04% → 66.38% | 21.31% → 67.78% | 4,534 / 4,647 |

The temporal rule adds **5,424** incorrect actor-hypothesis retirements in development and **5,598** on the separately seeded validation run. Reducing static false alarms does not justify this loss. The strict patch rule already has limits on sparse near-surface foreground evidence; this experiment does not claim that baseline is qualified for these cases either. Zero observed errors on the large-offset cases is not a zero-error guarantee; exact binomial intervals are included in each result file.

### Physical sampling counterexample

An explicit ray-cast scene contains a surveyed wall at x=7 m and a separate **3 × 2 × 20 cm** obstacle at x=6.935–6.965 m. It moves laterally at **0.4 m/s**, remains present at every frame, and never intersects the mapped static solids. With the 128-column, 13-elevation grid, one original-patch ray reports a −0.065 m residual at the source. At 0.1, 0.2 and 0.3 seconds the object lies between the beams and the same nine map-directed rays see static surfaces again. The classifier incorrectly supports retirement.

The observed residual sequence is also compatible with an empty static scene and one source-frame noise error. This is an existence counterexample to inferring absence from later clean rays; its occurrence probability is not estimated. The object is smaller than the two occupants in the previous mission benchmark, so this is an additional thin-obstacle stress case. It does not establish that the whole provisional tracker would emit the selected nine-point patch or that an end-to-end flight would collide. It does establish that this classifier alone cannot safely resolve the observation ambiguity.

## Recorded blocking-patch replay

On the prior v22 comparison's 75 recorded snapshots, the unchanged guard's forecast payloads reproduced **75/75 exactly**. The classifier suggested **zero additional retirements**. Retained sources lacked enough later frames or lacked the required original mapped-surface correspondence; those checks were not relaxed. Of 16 held-patch occurrences with 4–512 original points, six were visible sources, four failed geometry/map/motion gates, three lacked enough future observations and three lacked original-surface correspondence.

This replay is not a counterfactual flight and has no timing or task-success qualification. It shows that the statistical benefit in the synthetic residual benchmark did not fix the actual recorded blocker.

## Complementary LiDAR geometry experiment

The failed classifier motivated an acquisition test that obtains additional evidence instead of suppressing uncertain returns. All 512 paired cases start with a visible thin obstacle in front of the observer. They vary lateral velocity within ±0.05–0.65 m/s and obstacle width from 1–4 cm. The metric is **re-observation after the source, within the next 0.3 seconds**, not initial detection. The observer is fixed; this benchmark includes clean ray geometry only, without noise, dropout, physics or ROS/Gazebo transport.

| Sampling | Rays per later frame | Re-observed / 512 | Losses versus fixed grid |
|---|---:|---:|---:|
| Fixed grid | 1,664 | 138 | — |
| Replace grid with phase sweep | 1,664 | 226 | 89 |
| Preserve grid + targeted probes | 1,679 | 315 | 0 |

The replacement sweep loses some baseline coverage. The complementary version preserves **every original ray** and adds 15 phase-shifted rays in a fixed forward source region (five azimuth columns × three elevations). This yields **177 additional re-observations**, with zero baseline losses by construction in the clean independent-ray model. It adds **0.901% to ray count**, not a measured 0.901% runtime cost. **197 cases still remain unobserved.** No general coverage guarantee follows.

In the specific 0.4 m/s counterexample, complementary phases at 0.1 and 0.2 seconds re-observe the object that the fixed grid misses. The region was defined from the initial source direction, not the actor's future trajectory. A general adaptive region-selection controller and native sensor integration have not been implemented. These results justify an isolated sensor prototype, not risk retirement or model promotion.

## Automated tests

New focused suite: **9 passed**. It checks delayed versus visible-source handling, unique timestamps, missing source correspondences, persistent/current foreground returns, map and moving-latch gates, the known unsafe alias counterexample, ray count/unit directions and re-observation of that specific alias. The known unsafe classifier behavior is asserted as a counterexample; a passing unit test does not mean the classifier passes its separate integration gate.

Full suite: **673 passed, 1 failed in 78.89 s**. The sole failure remains the historical `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. No prior test was edited, skipped or marked expected-failure.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_temporal_noise.py
.venv/bin/python scripts/benchmark_room_temporal_noise.py \
  --count 10000 --seed 2026120401 --output /tmp/echorescue-temporal-noise
.venv/bin/python scripts/benchmark_room_temporal_noise.py \
  --count 10000 --seed 2026120403 --output /tmp/echorescue-temporal-noise-validation
.venv/bin/python scripts/replay_room_temporal_noise.py \
  --results results/room-map-diagnostic/interval-comparison/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-temporal-recorded-replay.json
.venv/bin/python scripts/benchmark_room_lidar_phase.py \
  --count 512 --seed 2026120402 --output /tmp/echorescue-lidar-phase
.venv/bin/python scripts/benchmark_room_lidar_complement.py \
  --paired-results /tmp/echorescue-lidar-phase/results.json \
  --output /tmp/echorescue-lidar-complement
```

Use fresh output directories. Both temporal-classifier benchmark commands intentionally return **exit status 1** because runtime-integration conditions fail; continue with the other commands separately. Raw results, source fingerprints, per-case decisions, confidence intervals and the physical counterexample are saved under `experiments/room_temporal_noise_benchmark_{1,2}`, `experiments/room_lidar_phase_benchmark_1` and `experiments/room_lidar_complement_benchmark_1`.

## Preservation and next useful work

The working model, mission defaults and every prior frozen source/evidence manifest remain unchanged. No flight used the rejected classifier; no new Gazebo success or training result is claimed.

Next: implement the complementary probes in an isolated CPU sensor profile with source-directed region selection, keeping the complete baseline scan and independent guard. Measure nearby-actor coverage, noise/dropout behavior, ownership/occlusion errors and actual compute cost before native integration. A temporal score may request more measurements, but these results reject using it to erase motion risk. Further PPO training should wait until the observation and safety-model bottleneck is resolved.
