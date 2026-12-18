# Early raw-foreground caution — 6 December 2026

**v33 remains unqualified: 0/2 complete development missions.** The new advice produced 74 independently certified retreat first commands and extended the failed traces, but neither drone left room 0. The warning component has substantial static/noise warnings and cannot detect bodies that produce no sampled return. No model or runtime was promoted.

## Implementation

`find_cue` examines only fresh delivered frames (age 0–0.35 s), with a ready declared-map registration. It warns on finite hit returns in front of an internal mapped solid by more than the original 0.06 m foreground limit. Returns must be within 4.2 m, height 0.65–3.35 m, and broadly ahead of the current route direction (cosine >0.25). External enclosure solids are excluded from this additional warning layer; the original tracker and guard still cover them. The most negative residual supplies the current cue. No actor labels, evaluator boxes or hindsight source region enter the runtime trigger.

A cue can activate a bounded 1.2 s caution episode. A measured 0.5 m source cell has a two-second rearming interval, and attempt memory is bounded to 128 entries. The planner considers only actually visited refuge positions within 1 m that offer at least 0.10 m more horizontal separation from the cue and sufficient reserve under an extra conservative uncertain-body hypothesis.

That hypothesis uses half-size [0.5, 0.5, 0.4] m, zero nominal velocity, the actual cue acquisition stamp and the unchanged 0.8 m/s unknown-motion bound. It is appended only to a separate planner forecast; all original tracks, raw points, map solids and cloud hazards are retained. The candidate must pass both the original planner admission/retreat/observed-space checks and the extra hypothesis check. Only then is it submitted to the unchanged independent guard, which recomputes its own certificate.

A warning cannot grant admission, remove a risk, widen a limit or create a measured refuge. If no extra cautious plan passes, the original planner remains the fallback. The executive differs from frozen v22 only by the agent import and caution/lateral/return telemetry. Mission arrival, trusted coverage, beacon search, return, settling, collision, stopping, uncertainty and compute requirements remain unchanged. The inherited sensor is v25 responsive 15-ray sensing.

## Controlled component benchmark

Ran **3,456 eight-frame sequences / 27,648 frames** in 70.41 s: three ray profiles, two viewpoints, four scene classes, three noise levels, three residual-pose bounds and sixteen trials per group. It reuses the frozen geometry/randomness treatments from the sensor-discrimination benchmark. Actual actor geometry is confined to synthetic ray generation and evaluator attribution of warning rays. An ideal ready map and uncompensated residual registration error are used; the runtime registration, caution latch and complete guard are not exercised by this component benchmark.

Representative stationary responsive-15 results, with 0.025 m range-noise standard deviation and up to 0.03 m residual pose error per axis:

| Scene | Sequences with any warning | Sequences where a real actor-hit ray contributed a warning | Sequences with no geometric actor sample |
|---|---:|---:|---:|
| Static wall/edge | 13/16 | 0/16 | Not applicable |
| Thin crossing body | 14/16 | 11/16 | 0/16 |
| Thin body between beams | 13/16 | 0/16 | 16/16 |
| Thin body behind column | 13/16 | 0/16 | 16/16 |

Only 10/16 crossing sequences select a body-hit ray as the strongest cue. Counting every warning as actor detection would therefore be misleading. In clean stationary controls, static geometry warns 0/16 and the crossing body contributes warnings 16/16; the between-beam and occluded bodies remain unseen and produce no warnings. Noise-generated warnings in those hidden-body scenes do not mean the actor was detected.

These are small, paired component-level samples, not deployed tracker false-positive/false-negative rates or independent geometric trials. Trial seeds are shared across treatments, and fixed geometric placements repeat. The warning layer is too noisy to promote as a detector, even though warnings only add planner caution and never retire risk.

## Actual updated CPU missions

| Seed | v32 steps | v33 steps | Raw-cue ticks | Certified executed caution first commands | Complete | Collision | Min body clearance | Max instrumented compute |
|---|---:|---:|---:|---:|---|---|---:|---:|
| 44010000000 | 62 | 78 | 38 | 12 | No | No | 0.993917 m | 237.97 ms |
| 48010000000 | 78 | 194 | 94 | 62 | No | No | 0.984673 m | 272.29 ms |

All 74 counted first commands match the independent guard's executed commands and have valid admission certificates. Warnings begin at tick 1 in both runs. The first executed cautious retreats occur at ticks 34 and 29. This is a general trigger, not a reconstruction that uses the terminal source's future location.

In the comparison run, caution is active without a protected retreat on 54 ticks, proposes a plan on 12 and finds candidates inadmissible on one; 11 ticks are inactive. Corresponding blocker counts are 87, 62, 2 and 43. A latched warning can remain active on ticks without a new raw cue. Lack of a protected cautious retreat is not treated as permission to execute a blind manoeuvre.

Both physically enter only room 0. Reference visibility coverage is [1.0, 0.4737, 0.0] and [1.0, 0.5789, 0.1842], including visibility through portals; this is not room inspection completion. Neither completes all search/return/settling requirements. Longer failed traces on these known, policy-dependent development cases are not evidence of general navigation success. No fresh held-out seeds were used.

At comparison tick 78, an active anchor exists and endpoint error is 0.21827 m, but extension reserve is 0.61982 m, below the unchanged 0.65 m return requirement. At blocker tick 194, extension reserve is 0.68531 m but endpoint error is 0.68953 m, outside the unchanged 0.30 m return tolerance; reserve also fails the 1.0 m new-refuge branch. Both short normal/loss clearances and terminal speeds pass their respective limits. Original uncertified final commands remain in the traces.

Both fail the 100 ms compute requirement. The instrumented sum includes planner, guard and fresh sensor acquisition, excludes some observation/executive/serialization work, and understates full-loop latency. Added forecast construction and dual checking increase overhead. No native Gazebo mission, real-drone flight, model training or successful moving-room model is claimed.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, using new output filenames/directories:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/benchmark_room_raw_caution.py \
  --trials 16 --output /tmp/room-raw-caution-benchmark.json

OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/room_raw_caution_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-raw-caution/reproduction-comparison
```

Repeat the mission with seed `48010000000` in another fresh directory. Failed mission exit status 1 is expected. Recorded benchmark rows, original mission traces, identity/source hashes and logs are under `results/room-raw-caution`. Recompute the derived summary using a fresh filename:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/analyze_room_raw_caution.py \
  --results results/room-raw-caution --output /tmp/room-raw-caution-summary.json
```

The component benchmark measures offline throughput, not control latency. The summary verifies its source hashes and separately counts actor-contributed warnings and actual certified control execution.

## Tests and preservation

Focused tests: **5 passed**. They verify isolated delivered-return warnings, rejection of dropout/stale/future/unregistered/behind-route inputs, original-input immutability, unchanged fallback without a cue, inability to override original admission rejection, retained original forecast risks, and executive equivalence apart from import/telemetry. Full regression: **756 passed, 1 unchanged historical failure in 73.58 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`. Results are archived in `results/room-raw-caution/full-tests.log`.

Application checks found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 436 parent sources and the previous evidence chain. PPO weights, earlier failed tests and benchmark evidence remain unchanged. No installer, runtime promotion or training was run.

## Next useful experiment

Evaluate a source-local temporal warning score against this single-frame baseline, with separate static-noise and genuine moving-body controls. It must not equate any warning with object detection, discard isolated foreground returns as harmless, or relax the independent guard. Measure whether it reduces unnecessary retreat while still warning early enough, then require complete timely development missions before further PPO training or held-out trials. The present trigger should not be promoted.
