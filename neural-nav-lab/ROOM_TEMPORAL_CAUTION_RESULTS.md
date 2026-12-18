# Source-local temporal warning scores — 6 December 2026

**No tested score is suitable as a replacement warning policy.** Temporal confirmation reduces static-noise warnings but also loses genuine body-contributed warnings. No score was connected to mission control, no new mission rollout or PPO training was run, and the moving-room model remains unqualified.

## Implementation

`TemporalCaution` associates current raw foreground warnings by their nominal mapped box and nearby registered horizontal position. Association allows 0.20 m plus the existing 0.8 m/s motion bound times elapsed scan time. This is a warning-association heuristic, not a proven object identity, a new motion limit or a statistical probability.

Each source counts distinct acquisition stamps only. Multiple returns in one scan, or repeated delivery of the same delayed scan, cannot count as new temporal evidence. Stale/future frames and unavailable map evidence do not update the score. Sources expire after a 0.4 s gap, memory is bounded to 128 source states, and a warning requires a current raw foreground return. It does not emit a current-object warning from history alone.

Three exploratory scores were compared with the frozen single-frame raw trigger:

- `two_frames`: at least two distinct scans within 0.4 s.
- `three_frames`: at least three distinct scans within 0.4 s.
- `decay_1p5`: at least two scans, with sum of `exp(-age/0.25)` at least 1.5.

No actor truth enters the score. Its output never grants admission, classifies a source as harmless or retires a risk. It is an offline component, not a changed guard or runtime policy.

## Paired sensor benchmark

Ran **3,456 eight-frame sequences / 27,648 frames**, evaluating four scores for **13,824 score-sequences**, in 109.38 s. The raw comparator exactly reproduces all five corresponding per-sequence fields from the frozen v33 benchmark. Scores consume identical scans and randomness; repeated geometries and paired seeds are not independent samples.

The benchmark includes three ray profiles, stationary/lateral viewpoints, static wall/edge, thin crossing, between-beam and occluded-body scenes, three noise levels, three residual-pose bounds and sixteen trials per group. Actor truth is used only to attribute warning rays. An ideal ready map and uncompensated residual registration error are used; full runtime registration, delayed delivery and closed-loop control are not benchmarked.

Representative stationary responsive-15 results, with 0.025 m range-noise standard deviation and up to 0.03 m residual pose error per axis:

| Score | Static sequences with warning | Sequences with body-contributed warning | Previously warned bodies no longer confirmed | Maximum added delay among retained body warnings |
|---|---:|---:|---:|---:|
| Raw single frame | 13/16 | 11/16 | 0/11 | 0 s |
| Two frames | 8/16 | 7/16 | 4/11 | 0.10 s |
| Three frames | 7/16 | 5/16 | 6/11 | 0.20 s |
| Decay ≥1.5 | 7/16 | 7/16 | 4/11 | 0.10 s |

Delays are conditional on a surviving body warning; lost warnings must not be hidden by quoting only the smaller conditional average. A body-contributed warning means a real actor-hit ray contributed to the score, not that every warning was a body detection. Nearby static-noise evidence can contribute to the same associated source; confirmation is not proof of motion.

With clean responsive-15 data and 4% dropout, raw, two-frame and decay scores retain body warnings in 16/16 crossing sequences; the three-frame score retains 15/16. Added delays are 0.10 s for two-frame/decay and up to 0.20 s for three-frame among surviving warnings. Static clean controls warn 0/16. None of these scores can recover a body that produces no sampled foreground return. Geometric misses and occlusion remain in the full recorded results.

The small sixteen-trial fractions are exploratory component comparisons, not production detector reliability or deployed-guard false-positive/false-negative rates. All three scores fail the intended screen of fewer static warnings without losing representative body-warning coverage. A lower warning count alone is insufficient to justify rollout.

## Delivered-frame replay and recovery timing

The replay uses only original v32 delivered scans, original runtime registration and the original waypoint at each control. It does not expose buffered future scans or change actions. The terminal source region and the previous sampled recovery deadline are used **only as hindsight evaluator labels**. The spatial region is horizontal, consistent with the guard's risk geometry, and is not the earlier three-dimensional owned patch or proof of source identity.

| Fixed trajectory | Score | Unique warned scans | First selected cue in terminal source region | Previous latest sampled optimistic recovery state |
|---|---|---:|---:|---:|
| Comparison | Raw | 26 | 49 | 50 |
| Comparison | Two frames | 14 | 50 | 50 |
| Comparison | Three frames | 7 | None | 50 |
| Comparison | Decay ≥1.5 | 9 | 50 | 50 |
| Blocker | Raw | 38 | None | 66 |
| Blocker | Two frames | 32 | None | 66 |
| Blocker | Three frames | 24 | None | 66 |
| Blocker | Decay ≥1.5 | 25 | None | 66 |

Raw warned ticks are 33/55, while unique warned scans are 26/38; repeated deliveries explain the difference. Temporal scores reject duplicate timestamps, so comparisons based only on tick counts would overstate temporal suppression. Replay trajectories differ from the actual v33 missions, whose warning counts must not be substituted into this table.

Two-frame/decay confirmation consumes the comparison case's remaining sampled margin: selection moves from step 49 to step 50. That deadline was an optimistic, hindsight recovery check omitting several constraints; meeting it does not prove a real recovery manoeuvre would be admitted. Three-frame confirmation loses the selected regional cue entirely.

In the blocker replay, the two-frame score has a confirmed return somewhere in the retrospective horizontal region at step 57, but never selects that source as its chosen cue. This is evidence for investigating source prioritization, not proof that the eventual obstacle or warning was available early with known identity. No score yields a demonstrated early selected trigger for both recorded failures.

No caution latch, retreat synthesis or independent command certificate is replayed here. The original controller would receive different later observations if actions changed. These are fixed-trajectory diagnostics, not successful mission simulations or control-timing results.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, using new output filenames:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/benchmark_room_temporal_caution.py \
  --trials 16 --output /tmp/room-temporal-caution-benchmark.json

OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/replay_room_temporal_caution.py \
  --results results/room-source-onset \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/room-temporal-caution-replay.json

PYTHONPATH=$PWD .venv/bin/python scripts/summarize_room_temporal_caution.py \
  --results results/room-temporal-caution --output /tmp/room-temporal-caution-summary.json
```

The frozen comparator covers trial indices 0–15; use the default sixteen trials or a subset for exact comparison. Complete per-sequence rows, timing, hashes, replay timelines and logs are under `results/room-temporal-caution`. Benchmark time is offline throughput, not sensor/control latency. No native Gazebo mission, new policy trial, fresh held-out navigation trial or PPO training is claimed.

## Tests and preservation

Focused tests: **5 passed**. They verify distinct-frame evidence, rejection of duplicate scans, stale/future/unregistered input handling, source expiry and spatial separation, decay timing and absence of a current warning without a current return. Full regression: **761 passed, 1 unchanged historical failure in 61.99 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`; no test was hidden or changed to pass.

Application checks found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 444 parent sources and the previous evidence chain. PPO weights, earlier failed tests and benchmark evidence remain unchanged. No installer, runtime replacement or promotion was run.

## Next useful experiment

Keep isolated raw warnings available and test source prioritization by recovery urgency rather than suppressing them or selecting only the strongest residual. Temporal evidence may help rank sources but must not be used as evidence that an unconfirmed thin-body return is harmless. Benchmark selected-body coverage and early selected-cue timing before any closed-loop pilot. The current temporal scores should not replace the raw warning layer.
