# Map uncertainty and continuation diagnosis — 4 December 2026

**Status: v22 remains unqualified; no model or application default promoted.** This is a separate declared-map experiment, not a sensor-only benchmark. PPO weights are unchanged.

## What changed

The new diagnostic runner captures raw measured scans, measured velocity, guard forecasts, risk boxes, proposed/selected controls, and the active measured refuge. Diagnostic runs are explicitly marked `diagnostic_timing_valid=false`; their timing cannot qualify a flight. The frozen v21 implementation and evidence were not edited.

Replay identified the v21 map rejection: three rays hit mapped wall box 8 just **1.683 mm from its doorway edge** in the nominal registered pose, although the measured ranges passed through the opening. The revised contradiction check erodes each map box by a declared **±0.06 m componentwise translation envelope**. A hit on this eroded box implies a hit on the original box for every origin translation in that envelope. Only a valid return more than **0.10 m behind that guaranteed hit** can contradict the map; two rays are required per box. Nominal grazing hits alone cannot invalidate it. Thin boxes with no eroded interior cannot supply a guaranteed-hit contradiction.

For patch support, the foreground allowance stays **0.06 m**. The allowance behind a declared first solid is **0.10 m**, matching the stated range envelope. This handles an observed +0.080 m noisy return without broadening the foreground threshold. Collision forecasts expand every mapped solid by **0.06 m on each face**, including detection-loss forecasts. Parent risk tracks, moving latches, cloud hazards, raw collision points, source-patch ownership, 0.8 m/s unknown-motion growth, clearance thresholds, refuge thresholds and braking requirements remain active.

These are declared measurement envelopes, not absolute guarantees about the simulator's Gaussian noise. Gaussian range errors are unbounded. Registration error is not independently certified by this prototype. A false map exactly coincident with an actor can still be observationally indistinguishable; a fingerprint cannot certify physical map truth. The profile remains experimental for these reasons as well as the failed missions.

## Actual execution

| Final v22 profile | Seed | Steps | Collision | Minimum body clearance | Map valid at stop | Complete mission |
|---|---:|---:|---|---:|---|---|
| CPU | 48010000000 | 51 | no | 0.991 m | yes | no |
| CPU | 44010000000 | 75 | no | 0.994 m | yes | no |
| Gazebo/ROS 2 | 48010000000 | 41 | no | 0.980 m | yes | no |

**0/3 complete missions.** Independent evaluation reproduced every launch decision and verified map/patch witnesses. Every trial failed continuation admission and the observed compute-deadline gate. None qualified search, return-and-hold or a real moving encounter. The runs stop after the first uncertified admission; that failed command remains in the audit and is not hidden by reporting zero collisions.

The initial interval-only prototype, before the asymmetric behind-surface allowance, stopped at 63 steps on CPU seed 48010000000. Its policy source is retained under `experiments/room_interval_prototype_1`, and its fingerprint matches the recorded run identity. This prototype and the instrumented replays are excluded from the three final-profile trials. Earlier v21 diagnostics reproduced its original 63- and 41-step outcomes exactly. The final v22 diagnostic reproduced the 75-step comparison outcome. No held-out seeds were consumed, and step counts are not treated as success metrics.

## Why continuation fails

The v21 comparison's selected trajectory had a **1.262 m** minimum over the normal 1.8-second flight check. Its 2.4-second detection-loss endpoint reserve was only **0.788 m**, limited by the uncertain track centred at `[4.653, 3.848, 1.648]`. No measured refuge anchor remained, so the 1.0 m new-refuge requirement applied. This distinguishes a failed extension reserve from a failed short-horizon route.

The final v22 comparison subsequently stopped at step 75. Its forecast retained an uncertain risk centred at `[3.037, 1.263, 2.053]`. The selected endpoint's detection-loss bound was **0.173 m**, and again there was no active measured refuge.

An offline reachability analysis encloses **every admissible 2.4-second endpoint** in a box by relaxing the spherical control cap to independent component caps, applying maximum/minimum component controls for 12 steps, and enforcing the required final 6 flight-braking plus 6 extension-braking steps. The first-order clipped dynamics are monotone in each command component. This is an outer bound; it ignores path collisions and terminal-speed restrictions. A 13,248-point covering grid plus its **0.067904 m** Lipschitz cover gives an optimistic maximum reserve of **0.240524 m**, below **1.0 m**. Thus, under this recorded forecast, denser route sampling cannot find an admissible new refuge. This proves an admission-model dead end, not physical impossibility in the true world. It does not justify deleting the track or lowering the thresholds.

Raw forecast attribution and the bound are saved in:

- `results/room-map-diagnostic/comparison/bound-attribution.json`
- `results/room-map-diagnostic/interval-comparison/bound-attribution.json`
- `results/room-map-diagnostic/interval-comparison/endpoint-bound-tight.json`

The earlier, looser outer-box calculation is retained separately as `endpoint-bound.json`; it did not prove impossibility and is not substituted for the tight calculation.

## Tests and preservation

Full suite: **655 passed, 1 failed in 77.09 s**. The sole failure is the unchanged historical `test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. Final focused suite: **19 passed**, including a random-programme containment test added after full-suite collection. Checks cover ray-box agreement, translation-corner guarantees, grazing rays, thin boxes, deleted solids, positive/negative range residuals, foreground evidence, enlarged collision solids through sensor loss, parent-risk preservation and moving latches. No historical test was edited, skipped or marked expected-failure.

Working-application preservation checks were rerun. Earlier source/evidence manifests are verified during sealing. No experimental runtime was installed into the working application; its existing model and default are preserved.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_static_prior.py tests/test_room_map_intervals.py
.venv/bin/python scripts/room_interval_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output /tmp/echorescue-interval-reproduction
.venv/bin/python scripts/evaluate_room_interval.py \
  --results /tmp/echorescue-interval-reproduction/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-interval-reproduction/evaluation.json
```

Use a new output directory. Failed missions and evaluations intentionally exit 1. For native simulation, source `/opt/ros/lyrical/setup.bash`, restore `PYTHONPATH="$PWD:$PYTHONPATH"`, set a unique `GZ_PARTITION`, and replace `--backend cpu` with `--backend native`. Gazebo requires local IPC permissions.

To reproduce the raw diagnostic, substitute `scripts/room_interval_diagnostic.py` for the mission runner. Its timings are not valid benchmarks. Then run:

```bash
.venv/bin/python scripts/analyze_room_map_capture.py \
  --results results/room-map-diagnostic/interval-comparison/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-interval-attribution.json
.venv/bin/python scripts/diagnose_room_map_reachability.py \
  --results results/room-map-diagnostic/interval-comparison/mission-results.json \
  --output /tmp/echorescue-interval-endpoint-bound.json
```

## Next useful work

Build an earlier retreat/viability check that preserves a revalidated measured escape refuge before the forecast reaches the demonstrated dead end. Test it first on these replayed risk sequences, including sudden foreground returns and sensor loss. A one-step extension certificate is not an invariant-safe-set guarantee. Improving PPO rewards or searching more candidates at the final failed state would not address the demonstrated issue. The measurement envelopes also need an independently tested registration-error model before any safety qualification or model promotion.
