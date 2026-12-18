# Provisional obstacle risks — actual results

3 December 2026. **No new flight model qualified.** Provisional perception checks improved and passed a frozen fresh-seed scan validation, but CPU/Gazebo flight diagnostics still failed on false caution. The existing application/default model and PPO weights remain unchanged. No cloud services or new PPO training were used.

## Implementation

New compact tracks are represented immediately as uncertain obstacles, before surface-motion confirmation. The guard keeps original observation timestamps, uses the inherited 0.8 m/s unknown-motion bound and minimum `[0.5, 0.5, 0.4]` half extents, and retains missing hypotheses for at most 0.8 seconds. Longer visibility gaps remain a limitation. Parent confirmed/uncertain tracks, raw hazards, full forecast point clouds, collision checks and all physical/task/admission gates remain intact.

Static decisions use repeated unique observations, centroid history and measured structural spans. Robust settling uses the 10th–90th percentile XY span (at most 0.25 m), together with low fitted speed or a bounded incoherent trend. A coherent slow-motion regression remains uncertain. Movement away from a settled reference reopens uncertainty. Confirmed observed motion is latched separately from weak surface-change evidence; a stationary window is not proof of immobility.

The final implementation also respects the inherited measured long-wall spans. Additional short-wall evidence handles sparse grazing-angle samples: the diagnostic found gaps of approximately 0.42–0.78 m between measured returns on a fixed wall. A provisional-only span extractor uses the original tracker's 1.0 m gap allowance and six-point minimum, with a shorter 0.8 m span threshold. These structural hints cannot remove inherited motion risks. Downsampling is confined to this extra structural evidence; it does not remove points from the safety forecast.

The selected experimental profile is `room_traffic_provisional_robust_v14h`, implemented in `room_provisional_robust_*`. Its advisory planner and actual guard have independent hypothesis state. New trace fields record provisional counts, geometry, original timestamps and retention status; qualification independently checks their accounting. The bounded programme/admission controller is preserved from the previous experiment.

## Tests and provenance

**563 tests passed in 68.11 seconds.** New regressions cover immediate caution, duplicate frames, stationary settlement, movement reopening, observation loss, motion-memory latching, measured wall support, preservation of parent risks, sparse angular sampling, real static-centroid histories, coherent slow motion and independent risk accounting.

Eight development scan prototypes were retained. No failed outcome was replaced. Original test-only fixtures in prototypes 2 and 5 lacked required tracker fields; those fixtures were corrected before the final freeze. Their original archived copies remain hash-verifiable. The recorded scan algorithms, inputs and results were not rewritten. `results/room-provisional/perception-summary.json` reports these two current-file differences explicitly.

The earlier diagnostic flight snapshot pins 169 sources. The final candidate pins **196 sources**, frozen before fresh validation, under `experiments/room_provisional_development_2/candidate.json`. It remains explicitly `development_only_not_qualified`; no parameter tuning followed the fresh validation results. All older qualified/release sources are preserved.

## Perception development and fresh validation

Each prototype used 16 sequences × 120 scans: four seeds, first/middle room viewpoints, and static/moving-occupant variants. The paired baseline and candidate received identical noisy registered frames. There are 960 static scans per cohort and four middle-room moving-occupant positive sequences. These are correlated scan replays without plant dynamics, not flight tests or object-recognition accuracy estimates.

The declared static gate requires zero confirmed-motion/raw-hazard scans and zero **visible individual provisional hypotheses with an observed span of at least 1.5 seconds**. Temporary caution is allowed and reported. The same criterion was retained through all development versions.

| Development prototype | Static scans with persistent individual hypotheses | Static scans with any provisional caution | Gate |
|---|---:|---:|---|
| 1: initial hypotheses | 331 | 781 | fail |
| 2: confirmed-trend latch | 331 | 781 | fail |
| 3: centroid sampling tolerance | 46 | 645 | fail |
| 4: short measured spans | 46 | 645 | fail |
| 5: temporal span support | 35 | 678 | fail |
| 6: angular sampling support | 19 | 671 | fail |
| 7: jitter coherence | 6 | 664 | fail |
| 8: robust span estimate | 0 | 649 | pass |

Every static cohort had zero confirmed-motion scans and zero raw-motion-hazard scans. The prototype changes concern additional **provisional** caution, not a claim that the static scene contains confirmed movers.

The final version was then frozen and validated on previously unopened seeds **39009000000–39009000003**, with no subsequent tuning:

| Frozen validation measure | Actual result |
|---|---:|
| Static scans | 960 |
| Static confirmed-motion/raw-hazard scans | 0 / 0 |
| Static scans with persistent individual hypotheses | 0 |
| Static scans with any temporary caution | 725 |
| Moving-occupant positive sequences with matched risks | 4/4 |
| Matched-risk scans, baseline → candidate | 265 → 435 of 480 |
| Per-sequence earlier-warning/coverage no-regression gate | pass |

Association to actors uses evaluator-only boxes and a 0.20 m margin after the guard runs. Matched-risk scans are not precision/recall, independent trials, or proof of collision avoidance. The corresponding development counts were 299 → 443 of 480.

**The passing perception gate was insufficient for navigation.** Temporary warnings were frequent: 649/960 development static scans and 725/960 fresh static scans. The longest uninterrupted stream of any provisional caution lasted 91 and 76 consecutive samples respectively, even though no individual hypothesis met the persistent-alarm criterion. Thus these results must not be described as a false-alarm-free or obstruction-free controller.

![Measured provisional-risk checks](results/room-provisional/perception-checks.png)

## Recorded reacquisition regression

Replaying the exact saved measured clusters from the prior experiment produces an actor-matched provisional risk at **step 199**, while the original motion-risk forecast first reports a risk at **step 205**: six control steps, nominally 0.6 seconds earlier. This refers to the later reacquisition episode, not first-ever actor visibility. The historical probe lacks wall-span metadata, so this conservative cluster replay supplies empty spans. It is not a new flight or a full raw-scan equivalence claim.

Result: `results/room-provisional/recorded-reacquisition-robust.json`.

## Actual CPU and Gazebo diagnostics

All runs below deliberately stop and save a failed partial mission at the first uncertified action. They do not constitute successful full flights, demonstrated close-encounter avoidance, or holdout success rates. Every row failed mission/safety qualification; no resets or teleports were added between legs.

| Profile / backend / seed / beacon | Stopped at step | Rooms | Collision | Min. audited body clearance | Returned |
|---|---:|---:|---|---:|---|
| Short-span prototype / CPU / 34010000000 / absent | 1 | 0/3 | no | 1.001250 m | no |
| Temporal prototype / CPU / 34010000000 / absent | 36 | 1/3 | no | 0.994926 m | no |
| Temporal prototype / Gazebo / 34010001000 / present | 64 | 1/3 | no | 0.980009 m | no |
| Final frozen / CPU / 34010000000 / absent | 12 | 0/3 | no | 0.994926 m | no |
| Final frozen / Gazebo / 34010001000 / present | 123 | 1/3 | no | 0.924665 m | no |

Every run recorded one non-freshness uncertified control before termination. The final CPU/Gazebo runs also failed the 100 ms computation requirement: median planner-plus-guard times were 96.34/101.02 ms, maxima 175.25/175.06 ms, and deadline misses 5/12 and 63/123. These short startup diagnostics and concurrent workloads are not a worst-case timing characterization. The observed maximum programme count remained 78, and independent extended-bound discrepancies were zero. Correct accounting did not make the missions successful.

Full verdicts and traces: `results/room-provisional/development-summary.json`.

## Remaining blocker

An evaluator-only audit associates **all 17 provisional hypotheses at the five refusal points with fixed geometry**, and none with the actor reference boxes, using a 0.20 m margin. The final two runs account for five of those hypotheses. Native actor associations use scene path references, not controller inputs or a claim of exact physical odometry identity. The very short first-room failures do not exercise close encounters with the actual moving actors.

The controller still repeatedly interprets newly sampled fragments of static geometry as new unknown movers. Passing per-object persistence checks does not prevent a sequence of temporary hypotheses from obstructing the whole controller. This is a startup/background-representation problem, and more PPO training cannot override its mandatory safety vetoes.

A deterministic replay of the final CPU refusal preserves **all 12 measured sensor/control observations** through the decision at step 12, before executing that failed action. It includes ranges, rays, sensor poses/offsets, ages and ego velocity. No simulator geometry is supplied to the controller. This is the regression input for the next implementation.

Evidence:

- `results/room-provisional/refusal-association-audit.json`
- `results/room-provisional/refusal-observation-replay-1/observations.json`
- `results/room-provisional/perception-summary.json`

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, using new output directories:

```bash
export PYTHONPATH="$PWD"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
.venv/bin/python -m pytest -q
.venv/bin/python scripts/benchmark_room_provisional_robust.py --output experiments/reproduce_provisional_development
.venv/bin/python scripts/validate_room_provisional_robust.py --output experiments/reproduce_provisional_scan_validation
.venv/bin/python scripts/room_provisional_robust_mission.py --seed 34010000000 --beacon absent --stop-on-safety-failure --output results/room-provisional/reproduce-cpu
```

Gazebo:

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_provisional_robust_reproduce
.venv/bin/python scripts/room_provisional_robust_mission.py --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output results/room-provisional/reproduce-native
```

Diagnostics:

```bash
.venv/bin/python scripts/replay_room_provisional_robust.py --input results/room-reserve/visibility-diagnostic-1/observations.json --output results/room-provisional/reproduce-reacquisition.json
.venv/bin/python scripts/capture_provisional_refusal.py --output results/room-provisional/reproduce-startup-refusal
.venv/bin/python scripts/diagnose_room_provisional_sampling.py
.venv/bin/python scripts/report_room_provisional_perception.py --output results/room-provisional/perception-summary.json
.venv/bin/python scripts/report_room_provisional.py results/room-provisional/development-1 results/room-provisional/temporal-cpu-1 results/room-provisional/temporal-native-1 results/room-provisional/robust-cpu-1 results/room-provisional/robust-native-1 --output results/room-provisional/development-summary.json
.venv/bin/python scripts/audit_room_provisional_refusals.py --summary results/room-provisional/development-summary.json --output results/room-provisional/refusal-association-audit.json
```

## Next useful work

Replace per-cluster static decisions with a persistent, measured-surface background reference so that rediscovered walls and clutter do not repeatedly restart unknown-mover hypotheses. Use the saved startup scan sequence as an acceptance test, alongside the actor reacquisition sequence and static/moving controls. Add controller-level false-veto checks to the scan metrics. Only after startup and full CPU/Gazebo missions pass should a new flight qualification cohort or PPO optimization begin.
