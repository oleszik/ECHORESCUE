# Measured-refuge continuity experiment — 4 December 2026

**Status: v23 failed development validation; do not promote.** No PPO weights changed, no held-out seeds were consumed, and the working application was not replaced. This retains v22's extra surveyed-map operating envelope and its unresolved registration/noise limitations.

## Implemented change

A new `ContinuityShield` adds a conjunctive admission gate: an originally valid programme must also preserve a return to a currently revalidated, actually visited refuge after its first command. Existing collision, motion-uncertainty, terminal-speed, braking, admission and reserve conditions remain mandatory. Unit tests verify that this gate cannot turn a previously invalid programme into a valid one.

The additional check simulates the proposed first 0.1-second command, 12 feedback return controls toward the measured anchor, six zero-command braking controls, and six further zero-command extension controls. Risk times include another **0.3 seconds** of blind-observation reserve. The return must remain at least **0.65 m** clear in both normal and detection-loss forecasts, finish within **0.30 m** of the anchor and slow to at most **0.15 m/s**. The unchanged original 1.8-second programme and 2.4-second extension contracts are also checked separately. This extra finite return check is not a guarantee of continued feasibility after new observations.

The refuge selector considers only actually occupied positions previously admitted to measured history with at least 1.0 m reserve. It selects a nearby refuge using buffered reserve rather than always selecting the closest protected point. Retreat takes priority beyond 0.35 m separation or below 0.95 m buffered reserve. Unknown-motion growth remains **0.8 m/s**; no risk, outlier, raw collision point, map solid or cloud hazard is removed by this change.

The planner and safety controller use separate guard instances. Every selected return witness is recomputed against the planner's independently maintained forecast. Post-run evaluation checks agreement, the delay margin, and that certified anchors appear in the qualified measured position history. This checks independent state using shared pure certificate code; it is not a second implementation of the certificate mathematics.

## Executed results

| Backend | Seed | Steps before failure | Collision | Minimum body clearance | Early-retreat steps | Complete mission |
|---|---:|---:|---|---:|---:|---|
| CPU | 44010000000 | 7 | no | 0.994 m | 3 | no |
| CPU | 48010000000 | 40 | no | 0.991 m | 6 | no |
| Gazebo/ROS 2 | 48010000000 | 8 | no | 0.980 m | 5 | no |

**0/3 complete missions.** Launch decisions reproduce, selected-witness rechecks agree, and certified anchors are measured in all three trials. The runs stop after their first uncertified admission. That final failed certificate remains in each audit; zero collisions does not make these passed missions. Search, return-and-hold, continuation admission and observed compute deadlines still fail.

Maximum observed combined planner/guard times were **295.2 ms**, **285.1 ms**, and **109.4 ms**, respectively, against the unchanged **100 ms** gate. The additional return batches add work beyond the inherited candidate count; the inherited `programmes_checked` field counts original candidate programmes, not all extra return rollouts. No timing qualification is claimed.

The stricter gate stops earlier than v22's 75-, 51-, and 41-step outcomes on these development cases. This is a conservative refusal, **not an improvement in task performance**. In the native trial the drone was only **0.00190 m from home** at failure. Early retreat alone cannot solve the demonstrated issue.

## Root-cause evidence

A fixed-input shadow replay of the preceding v22 75-step comparison reproduced **75/75 forecast payloads exactly**, preserved measured-anchor ownership, and first refused at control 7. The recorded v22 controller first refused at control 75. This replay evaluates decisions on the original measured trajectory; it is neither a counterfactual flight nor a timing benchmark.

At control 7, an uncertain retained patch centred at `[0.671, 8.559, 1.380]`, originally observed at 0.4 seconds, blocks the return extension. Its owned source patch contains nine returns across three azimuth columns and 1.337 m of height. Eight meet the map-support range thresholds; one has a **−0.065374 m** residual, just beyond the unchanged **−0.06 m foreground cutoff**. There is no latched measured motion, but the original patch therefore lacks full map corroboration. The new controller correctly retains its uncertainty rather than using a nearby/newer patch or silently discarding that return.

The comparison's return-extension reserve drops from **0.849 m at step 5** to **0.672 m at step 6** and **0.593 m at step 7**, below 0.65 m. Return endpoint errors remain under 0.006 m: reaching home is not the limiting condition. It is the growing uncertainty around the retained source. A single foreground residual can be either noise or a real foreground return; this experiment does not establish which using runtime truth labels. It does not justify simply widening the threshold to make the case pass.

These results reject the hypothesis that adding a larger finite return reserve alone resolves the prior dead end. New observations can change the risk set, and repeatedly extending an unknown object's finite motion envelope can invalidate even a nearly stationary refuge.

Evidence is saved under `results/room-continuity`, including `shadow-replay-with-support.json`, `first-refusal-diagnosis.json`, full mission traces, preflight inputs, map witnesses and independent audits. The earlier shadow output without support details is also retained.

## Tests

- Full suite: **664 passed, 1 failed in 77.84 s**.
- New focused suite: **8 passed**.
- The sole full-suite failure remains the historical `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. It was not edited, hidden, skipped or marked expected-failure.

New checks exercise open-space return, absent measured anchors, extra blind-motion growth, retained raw obstacles, witness tampering, measured-anchor selection and early-retreat priority, preservation of inherited rejection, and invalidation by newly observed risk. Existing sensor, map, collision, ownership and endpoint-bound tests remain in the full suite.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_refuge_continuity.py
.venv/bin/python scripts/room_continuity_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 44010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output /tmp/echorescue-continuity-reproduction
.venv/bin/python scripts/evaluate_room_continuity.py \
  --results /tmp/echorescue-continuity-reproduction/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-continuity-reproduction/evaluation.json
.venv/bin/python scripts/replay_room_refuge_continuity.py \
  --results results/room-map-diagnostic/interval-comparison/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-continuity-shadow.json
```

Use a new output directory. Failed mission/evaluation commands intentionally exit 1. For native simulation, source `/opt/ros/lyrical/setup.bash`, restore `PYTHONPATH="$PWD:$PYTHONPATH"`, set a unique `GZ_PARTITION`, and replace `--backend cpu` with `--backend native`. Gazebo requires local IPC permissions.

## Preservation and next useful work

Prior candidate sources and sealed evidence remain unchanged. The application preservation audit was rerun; the current model/default were not promoted or replaced.

The next useful experiment is a separately declared, temporally validated measurement/noise model for map-consistent patches, evaluated against nearby foreground actors, mixed static/actor patches, partial occlusions and sensor loss. It must report missed-actor and false-alarm rates before being used to retire uncertainty. The present single-return cutoff and whole-patch motion proxy are the measured bottleneck. More PPO training, more final-state route samples, or another arbitrary retreat margin would not address it. Any probabilistic noise treatment must state its error budget and retain the independent collision controller; it cannot be presented as an absolute bounded-error guarantee.
