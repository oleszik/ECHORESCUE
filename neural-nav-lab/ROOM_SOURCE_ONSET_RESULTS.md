# First raw source evidence and intervention timing — 6 December 2026

**The terminal refusals are traceable to single foreground mismatches in otherwise map-aligned source patches.** One owned patch has 1 violating return out of 40; the other 1 out of 37. The raw timing shows that reacting only to these terminal owned sources is too late under the current model. An earlier raw cue exists in the comparison case, but this audit does not establish an online early-warning solution for both cases. No classifier, planner or model was promoted; moving-room navigation remains unqualified.

## Capture and preservation of policy execution

A separate diagnostic process captures delivered scans, buffered acquired scans, original map registration, owned source proofs, measured source geometry, refuge history and the existing reachability snapshots. Buffer contents are read only for diagnosis: newer buffered scans are **not exposed to control**. Both command sequences exactly reproduce the frozen v32 originals, ending at steps 62 and 78 without collisions. All diagnostic timing is invalid for performance qualification.

The final reachability witness identifies the particular retained/uncertain source analysed. Source ownership is taken from the frozen guard's exact source stamp/centre key, not from an arbitrary nearby patch. The declared surveyed static map is unchanged.

## Exact owned-source evidence

| Case | Source acquisition stamp | Owned returns | Foreground violations below −0.06 m | Minimum signed residual | Vertical span | Azimuth columns | Nominal mapped box |
|---|---:|---:|---:|---:|---:|---:|---:|
| Comparison | 5.9 s | 40 | 1 | −0.060910 m | 2.53683 m | 6 | 6 |
| Blocker | 7.7 s | 37 | 1 | −0.069734 m | 2.65147 m | 6 | 6 |

Neither patch has a residual above +0.10 m. Both have sufficient point count, vertical span and angular support, but fail the original strict all-return map-support requirement. Box 6 is the lower slab of the first portal wall in each declared floor plan. These nominal correspondences do not establish that the unmatched return is noise rather than a real foreground body.

A large patch of mapped-wall returns plus one foreground return also does not establish that the whole wall is moving. Equally, discarding the lone return would not establish that a thin body is absent. Prior frozen thin-body/occlusion counterexamples still apply. The limit was not widened, no return was discarded and no risk was retired by this analysis.

## Acquisition, delivery and ownership

| Case | First control with terminal source scan in acquisition buffer | First control receiving that scan | First exact owned uncertain hypothesis | Delivery delay |
|---|---:|---:|---:|---:|
| Comparison | 60 | 62 | 62 | 0.20 s |
| Blocker | 78 | 78 | 78 | 0.00 s |

The acquisition buffer is internal sensor instrumentation, not evidence that the controller had early access. The blocker has no base scan delay, so removing delay cannot be the common cure. The exact terminal source becomes an owned uncertain hypothesis at the same tick as anchor loss. These are control indices in the existing trace; physical timestamps are recorded separately.

## Earlier raw evidence in a retrospective spatial region

The analyzer queries a registered spatial region around the eventual source over the preceding two seconds. The region and its size come from the terminal hypothesis, selected in hindsight. It uses each scan's original runtime registration. This is **not the original track-ownership segmentation**, source identity proof or an online-ready trigger; counts can differ from the owned terminal patch.

- Comparison: below-limit residuals occur at scan stamps 4.7, 4.8, 5.7 and 5.9 s. The 4.7 s and 4.8 s scans reach the controller at steps 49 and 50, while no provisional source hypotheses are emitted at those ticks. Their minimum residuals are −0.062577 m and −0.090877 m. A raw-caution layer could therefore have a signal to investigate before the later composite source appears, but this audit has not established that these are the same object or a reliable warning.
- Blocker: no below-limit residual appears in this queried region among the inspected delivered scans before the terminal 7.7 s frame. Earlier queried returns are within the signed range limits. Missing or unmatched spatial samples cannot be treated as proof that no body existed.

Thus an earlier cue exists in one case, not a demonstrated trigger for both. Repeated map-surface matches do not by themselves exclude a thin mover that can emerge, pass between beams or remain occluded.

## Favourable earlier-detection counterfactual

For the last 21 measured control states, the analyzer assumes the final source was already detected at its later measured centre and half-size, with zero base age. This is deliberately favourable **hindsight information**, not an available forecast. Every actual earlier risk is retained. It revalidates only actually visited refuge positions with the original 1 m distance/0.65 m reserve selection rule, and checks 89 programmes (zero plus the 88-programme library) using the existing dynamics, admission, cap, braking suffix and retreat mask.

Static-map solids, raw points, cloud hazards and the planner's historical observed-space restriction are omitted in this counterfactual. Passing plans are therefore **optimistic candidates, not full guard certificates**. Hypothetical early execution would also change later states and observations; the actual trajectory is held fixed here solely for diagnosis.

| Case | Latest sampled state with an optimistic passing candidate | Before terminal source acquisition | First later state where the optimistic reachability bound rules out both branches | Before acquisition |
|---|---:|---:|---:|---:|
| Comparison | step 50 (4.9 s) | 1.0 s | step 52 (5.1 s) | 0.8 s |
| Blocker | step 66 (6.5 s) | 1.2 s | step 67 (6.6 s) | 1.1 s |

At comparison step 51, no sampled programme passes, but the upper bound remains inconclusive; do not infer continuous infeasibility from sampling alone. The table covers the inspected discrete trajectory states, not all earlier times or every possible route. The latest candidate is not a proven necessary or sufficient intervention deadline.

The result nevertheless limits a proposed fix: merely processing the terminal source at its acquisition time would still be later than the optimistic recovery window in these hindsight scenarios. Source-specific reactive retreat alone is not demonstrated to recover these failures. Earlier geometric caution or a better justified source model is needed, and either must be tested in actual closed-loop missions.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/capture_room_source_onset.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-source-onset/reproduction-comparison
```

Repeat with seed `48010000000` in a fresh directory. Failed original mission exit status 1 is expected. Captures contain raw frames, exact source proofs, registration and measured-state histories. They do not change the original v32 policy. Reproduce the analysis using a fresh filename:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/analyze_room_source_onset.py \
  --results results/room-source-onset \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/room-source-onset-summary.json
```

Recorded captures, per-frame evidence, all 42 hypothetical earlier-state checks and verification logs are under `results/room-source-onset`. No native Gazebo flight, fresh held-out trial, new closed-loop policy or PPO training is claimed.

## Tests and preservation

Focused tests: **4 passed**. They verify exact single-return threshold accounting, no mutation or risk retirement, dropout exclusion from a hindsight region, protected-unknown recovery refusal, preservation of earlier risks and explicit separation of optimistic candidates from flight certification. Full regression: **751 passed, 1 unchanged historical failure in 76.37 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`; no test was hidden or changed to pass.

Application checks found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 432 parent sources and the previous evidence chain. PPO weights, earlier failed tests and benchmark evidence remain unchanged. No installer, runtime promotion or training was run.

## Next useful experiment

Test an early raw-foreground caution trigger as planner advice, beginning with the comparison case's delivered steps 49–50 and the same independent guard. Benchmark false warnings on static/noisy wall edges and missed warnings on genuine thin moving bodies before claiming a source estimator improvement. The blocker case requires a source-independent precaution or stronger evidence; do not claim that a single retrospective region provides its missing early trigger. A complete timely search-and-return mission is still required for qualification.
