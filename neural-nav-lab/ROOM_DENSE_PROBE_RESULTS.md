# Dense interleaved sensor evidence — 5 December 2026

**v29 remains unqualified: 0/2 complete development missions.** Both CPU runs stopped at first uncertified admission, without collisions. Added sensing did not provide a consistent navigation improvement. No PPO training or model promotion occurred.

## Implementation

`DenseAttention` inherits measured-source selection, orphaned-target preemption and the 0.6 s source retention from v25. It replaces 15 added rays with 117 directions: 13 azimuth samples and 9 elevation samples, interleaved over three phases. The directions are centred on the measured source rather than a hidden actor or evaluator witness. This supplies additional angular samples over time; it does **not** create physical viewpoint/parallax motion or implement a new temporal risk classifier.

The original 1,666 baseline rays remain unchanged, for at most 1,783 total rays. The frozen probe pipeline retains baseline noise/dropout, independent extra-ray noise, estimated pose and timestamp-correct delayed fusion. The dense sensor cannot retire risks. The mission uses the original v22 planner and independent guard, not either rejected staging planner. Range/pose envelopes, unknown motion bound, source corroboration rules, admission requirements and all search/return gates remain unchanged.

## Actual CPU results

| Seed | v25 steps | v29 steps | Complete | Collision | Min body clearance | Max instrumented compute |
|---|---:|---:|---|---|---:|---:|
| 44010000000 | 75 | 62 | No | No | 0.993917 m | 211.30 ms |
| 48010000000 | 52 | 79 | No | No | 0.991373 m | 186.62 ms |

Both physically entered only room 0. Reference visibility coverage was [1.0, 0.6316, 0.3026] and [1.0, 0.5526, 0.0789], including visibility through portals; this is not completed room inspection. Neither completed search/return/settling. Both exceeded the 100 ms requirement. The instrumented sum includes planner, guard and fresh sensor acquisition but excludes some observation/executive/serialization work; it is a lower bound on full-loop latency. Results come from known development seeds, not held-out generalization trials.

At the last comparison tick, the selected programme's short normal/loss clearance was 0.4670 m, also below the 0.65 m requirement. Its 2.4 s extension bound was 0.1044 m and no active refuge anchor remained. The blocker case had short clearance 0.9569 m, but extension bound 0.6022 m and no anchor, failing the unchanged 1.0 m new-refuge requirement. These describe the selected finite-batch programmes, not a proof over all possible policies.

## Evidence capture and visibility analysis

A separate diagnostic capture reproduced the comparison run's entire command sequence exactly. Its timing is explicitly invalid for qualification. The existing offline visibility analyzer selected four hypothesis snapshots (three retained), giving 12 radius-specific outer-region tests at radii 0, 0.01 and 0.25 m. **Whole-region exclusions: 0/12 baseline and 0/12 dense.** All 12 retained nominal sampling holes. Two of three retained snapshots had delayed probe targets more than 1 m away; current attention cannot alter already acquired delayed frames.

All original source locations had later nearby mapped-surface support in 4/4 selected snapshots, with both baseline and dense sensing. This correspondence is not equivalent to excluding every possible thin or occluded body. The prior physical counterexamples remain relevant; no uncertainty was erased from these observations.

The terminal source proof contained **41 returns**. One signed residual lay below the fixed foreground limit: **−0.0618518 m**, versus the allowed −0.0600000 m. The largest positive residual was +0.0509332 m. The strict all-source check therefore marked the source unsupported. This is a measurement/map discrepancy; the diagnostic does not establish whether the offending return is noise or an actual foreground body. The limit was not widened and the return was not discarded.

More samples do not automatically solve a strict all-return ambiguity test, especially with Gaussian noise and scan delay. These experiments do not establish that physical viewpoint motion cannot help; they show that this denser angular scan alone did not resolve the mission blocker.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/room_dense_probe_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output results/room-dense-probe/reproduction-comparison
```

Repeat with seed `48010000000` in another fresh output directory. Failed missions return exit status 1. The recorded ordinary runs are in `results/room-dense-probe/{comparison,blocker}`; identity files record the model, map, sensor, guard and executive hashes.

For capture, substitute `scripts/room_dense_probe_visibility_capture.py` and a fresh output directory. Analyze the existing recorded capture with:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/analyze_room_probe_visibility.py \
  --results results/room-dense-probe/diagnostic-comparison/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/dense-probe-visibility.json

OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/analyze_room_dense_probe_results.py \
  --results results/room-dense-probe \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be
```

The second command regenerates derived summary/residual JSON; it does not change original mission traces. Visibility testing is an offline sufficient exclusion diagnostic under declared error/shape assumptions, not a Gaussian bounded-error proof or a source-consistent actor existence proof. No native Gazebo or real-drone claim is made.

## Tests and preservation

New tests cover 117 unit rays and distinct phases, orphaned-source preemption, stale/future-source rejection, absence of an oracle fallback, bitwise baseline noise/pose/RNG preservation, delayed-frame ray identity and baseline-equivalent reset. Full regression: **726 passed and 1 unchanged historical failure** in 82.68 s. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`. Results are archived in `results/room-dense-probe/full-tests.log`.

The application preservation audit found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 397 parent source hashes and all previous frozen evidence, including historical failing tests. No application installer, model training or promotion was run.

## Next useful work

A useful next experiment is a controlled sensor benchmark measuring false uncertain returns and missed thin moving bodies across pose error, noise and scan age, followed by physical viewpoint tests only where the unchanged guard admits them. Repeated nearby surface matches alone must not erase a possible mover. Calibrate and validate any proposed temporal estimator against both static-edge noise and actual foreground targets before spending more PPO training or attempting new held-out missions. The current model remains unqualified for these moving-room missions.
