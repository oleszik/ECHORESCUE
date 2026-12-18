# Declared static-map experiment — 4 December 2026

Status: development candidate v21, **unqualified**, not promoted to the application default. No PPO weights changed. This experiment supplies additional surveyed geometry; it is not a sensor-only benchmark improvement.

## Implementation

New modules load an explicitly pinned map manifest and static AABBs, register measured scans by translation, corroborate original object-owned patches, and retire only additional provisional hypotheses supported by that map. Parent confirmed/uncertain tracks, moving-latched objects, raw collision points and cloud hazards remain active. Mapped solids also remain in normal and detection-loss collision forecasts. The planner and independent guard have separate state. The original sensor-only modules and application default are unchanged.

Map generation is a publication operation using simulator static geometry. Actor paths and evaluator support labels are not runtime inputs. File hashes establish artifact identity, not physical map correctness. Registration assumes a surveyed immutable map with world-aligned orientation. Observable free-space contradictions revoke map-based retirement. A stopped actor exactly coincident with an incorrect declared solid is not distinguishable from a real solid in one scan; a regression test explicitly records this limitation. This is not a universal detector of false maps.

## Executed results

All trials used the original safety margins, the 0.8 m/s unknown-motion bound, the frozen PPO model, one reset, and stop-on-first-uncertified-admission. These were development probes, not a held-out qualification campaign.

| Backend | Seed | Control steps | Collision | Minimum body clearance | Complete mission |
|---|---:|---:|---|---:|---|
| CPU | 48010000000 | 63 | no | 0.991 m | no |
| CPU | 44010000000 | 41 | no | 0.994 m | no |
| Gazebo/ROS 2 | 48010000000 | 42 | no | 0.980 m | no |

**0/3 complete missions.** Independent evaluation reproduced all launch decisions and verified original patch/map witnesses in all three trials. Each failed continuation admission and the observed compute-deadline gate. None reached a qualifying moving encounter, completed the search, or returned and held at home. No collision is not equivalent to a passed mission.

In the first CPU trial, map support was revoked at trace step 62 for mapped box 8 despite a 97.9% scan match. Maximum combined planner/guard time was 134.9 ms against the 100 ms gate. The supplied map was generated from the same static scene, so this is evidence that the present nominal-ray contradiction test is too brittle under measured pose/ray noise near occlusion boundaries. Gazebo also revoked support, for boxes 7 and 11. The second CPU trial still failed with map validation active, showing that false map revocation is not the only blocker. More PPO training would not fix this admission-model limitation.

The extra map therefore does **not** presently solve the navigation problem. No held-out seed was consumed after these failures. No model or profile was promoted, and no experimental code was installed over the working application.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_static_prior.py
.venv/bin/python scripts/room_mapped_mission.py \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --seed 48010000000 --beacon present --backend cpu \
  --stop-on-safety-failure --output /tmp/echorescue-mapped-reproduction
.venv/bin/python scripts/evaluate_room_mapped.py \
  --results /tmp/echorescue-mapped-reproduction/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --output /tmp/echorescue-mapped-reproduction/evaluation.json
```

A failed mission/evaluation intentionally returns exit status 1. Use a fresh output directory for each run. For native simulation, source `/opt/ros/lyrical/setup.bash`, restore `PYTHONPATH="$PWD:$PYTHONPATH"`, set a unique `GZ_PARTITION`, and replace `--backend cpu` with `--backend native`. Local Gazebo IPC permissions are required. Runtime timing is host-dependent.

Raw results, per-step witnesses, map-validation records and independent audits are under `results/room-mapped/{development-blocker,development-comparison,native-blocker}`. The map manifest and files are under `experiments/room_static_maps_1`.

## Automated tests

Full suite: **645 passed, 1 failed in 75.90 s**. The sole failure is the unchanged historical `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. Focused new suite: **10 passed** (including two protection/latch cases added after full-suite collection). No tests were skipped or marked expected-failure to hide it. Logs are saved under `results/room-mapped`.

## Preservation and next work

Verified all 299 parent candidate source hashes, all 704 previously sealed evidence hashes and all 135 original release inputs. Application preservation checks found no unexpected changes. The working multi-drone default and the original static-room 20/20 qualification remain intact.

Next useful work is a scan-replay diagnostic that captures raw rays at the first map contradiction and first infeasible continuation. Replace nominal-ray mismatch inference with conservative pose/range uncertainty intervals, then test actor/occlusion counterexamples without relaxing unknown-motion bounds or clearance gates. Separately determine which protected risk or retained hazard makes the valid-map CPU comparison infeasible. Only a candidate that passes those development checks should consume fresh seeds or justify further PPO training.
