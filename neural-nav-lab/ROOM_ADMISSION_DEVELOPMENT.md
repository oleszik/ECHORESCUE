# Refuge admission and bounded backup checks — development only

3 December 2026. **No new model qualified.** The application default and frozen PPO weights remain unchanged. This work adds two versioned experimental controllers and retains every failed replay. It uses local CPU/Gazebo resources.

## What changed

**Admission v12** (`room_admission_*`) batches all predicted positions into distance queries. Static/raw-return distances are shared between the normal and detection-loss scenarios; no points, hazards, tracks or uncertainty bounds are removed. Tests compare all predicted positions, velocities and clearances with the old model within 2e-14, including confirmed/retained tracks, nonzero observation ages and both CPU/native acceleration limits.

The controller keeps previously occupied measured positions as candidate refuges. Every proposed action needs the inherited 18-step, 0.1-second normal/loss clearance certificate (at least 0.65 m), six final zero setpoints and terminal speed at most 0.15 m/s. Admission adds six more simulated braking steps. Their minimum normal/loss clearance must be at least 0.65 m when returning within 0.30 m of a currently revalidated refuge, or at least 1.0 m when stopping at a new refuge. The extra steps integrate residual velocity; they do not assume an instantly stationary endpoint. The actual body-clearance gate remains 0.20 m. Physical entry, coverage, beacon search, return and stability gates remain unchanged.

**Reserve v13** (`room_reserve_*`) checks at most two preferred programmes first and searches the bounded fallback only if those fail. It retains geometric refuge history across dropouts, but revokes the active anchor and backup until fresh sensing revalidates them. It prefers a nearby protected refuge and switches to inward retreat before separating more than 0.35 m from it or losing the 0.9 m reserve threshold. The guard still has no goal, route map, simulator boxes or actor identities. The planner and guard maintain separate forecast/sensor-processing state.

The local planner evaluates 74 programmes. Each guard decision checks at most 88 programmes (observed maximum 78 including repeated preferred checks). **A fixed candidate limit does not prove a wall-clock deadline or search completeness.** The new qualification audit additionally requires refuge evidence, independently matching extended bounds, bounded candidate counts, early-retreat direction and planner-plus-guard computation at most 100 ms on every recorded control.

These are finite-horizon model certificates. They are not invariant safe sets, guarantees against unseen objects, universal escape proofs, real-flight validation or new PPO training. A failed search is explicitly marked uncertified; best-effort actions do not become safe certificates.

## Tests

The final full suite passed **534 tests in 67.62 seconds**. Earlier v12 validation passed 526 tests in 86.77 seconds. Added regressions cover numerical equivalence, the six-step braking extension, malformed/overspeed proposals, independent admission accounting, measured refuge history, dropout revocation/revalidation, preferred-plan work, retreat direction and deadline failures. Synthetic audit fixtures are tests of the audit interface, not flight evidence.

Sources are pinned separately: 118 inputs in `experiments/room_admission_development_1/candidate.json`, and 126 in `experiments/room_reserve_development_1/candidate.json`. Supplemental analysis/test sources have their own hashes. All older frozen sources remain intact. The first v12 pilot's pre-option runner is additionally retained under its result directory's `source_snapshot`; adding the optional early-stop flag did not change that pilot's controller/physics.

## Actual flight results

These are **retained development scenes**, not a fresh holdout cohort or an estimate of held-out success rates. Four runs intentionally stop at the first uncertified action, after recording its physical step and complete partial trace. They have not completed the mission and cannot count as successes or collision-free full flights.

| Controller / backend / seed / beacon | Stopping condition | Steps | Rooms | Collision | Min. audited body clearance | Returned | All gates |
|---|---|---:|---:|---|---:|---|---|
| v12 CPU / 34010000001 / present | Full mission budgets exhausted | 2521 | 2/3 | no | 0.027120 m | no | fail |
| v12 CPU / 34010000000 / absent | First admission failure | 205 | 2/3 | no | 0.575869 m | no | fail |
| v12 Gazebo / 34010001000 / present | First admission failure | 202 | 2/3 | no | 0.642078 m | no | fail |
| v13 CPU / 34010000000 / absent | First admission failure | 205 | 2/3 | no | 0.724077 m | no | fail |
| v13 Gazebo / 34010001000 / present | First admission failure | 259 | 2/3 | no | 0.650976 m | no | fail |

The full v12 run still violated the physical clearance requirement and contained 496 uncertified controls. The early-stop runs each recorded one non-freshness uncertified control before termination. The short v13 runs also failed the minimum real-encounter requirement; their lack of collision is not evidence of full close-encounter robustness. No failed seed was replaced. No new qualification cohort was launched.

Full traces, identities, individual failed gates and summaries:

- `results/room-admission/development-summary.json`
- `results/room-reserve/development-summary.json`

Independent extended-bound discrepancies were exactly zero in all five recorded runs. Agreement did not prevent the failed physical/task/certificate outcomes.

## Measured computation

Timing is planner computation plus the independent guard's complete filter, including its sensor processing; Gazebo transport and offline evaluation/telemetry are outside this metric. Measurements include local scheduling effects and concurrent workloads. The controller paths differ, so this is not an isolated microbenchmark or a worst-case timing guarantee.

| Controller / replay | Median | 95th percentile | Maximum | Controls over 100 ms |
|---|---:|---:|---:|---:|
| v12 CPU / absent | 130.64 ms | 208.07 ms | 282.84 ms | 162/205 |
| v12 Gazebo / present | 121.61 ms | 192.21 ms | 230.55 ms | 144/202 |
| v13 CPU / absent | 61.78 ms | 88.70 ms | 111.65 ms | 3/205 |
| v13 Gazebo / present | 71.96 ms | 94.48 ms | 132.30 ms | 7/259 |

Within those v13 runs, guard **selection alone** had median/95th/max times of 1.026/1.848/8.351 ms on CPU and 1.203/1.830/10.507 ms in Gazebo. Perception and route planning still cause full-path deadline misses. The initial v12 fixed-state select benchmark was 20.14–27.53 ms; unlike the previous dense turning search, it did not recover that saved late state. Different search coverage must not be presented as an equivalent certified recovery at higher speed.

![Measured control timing](results/room-reserve/control-latency.png)

## Why the admission still fails

A deterministic CPU replay captures the first v13 refusal at step 205, measured position `[4.31381346, 2.86337786, 2.05052708]`. The guard has 31 retained refuge positions but no currently valid nearby anchor. The selected timed bound is 0.597347 m, and the extra braking reserve is 0.138553 m.

A diagnostic oracle evaluated 31,205 two-direction programmes with five switch times and the same braking suffix. It found **zero** passing the inherited timed certificate, zero meeting admission, and zero returning to any retained refuge under the same evaluated bounds. The best sampled timed bound was 0.597347 m. This finite sample **does not prove global infeasibility** or that no other continuous control programme could work.

The trace shows no motion tracks or raw motion-hazard sets through step 204. Both appear at step 205 while sensing is fresh. A saved perception probe records an earlier actor-corresponding cluster at step 49, then a later matching cluster acquired at step 199. Surface-motion novelty becomes available at step 205, about 0.6 seconds after this later acquisition. The delay refers to **reacquisition**, not first-ever visibility. At that point the first novel returns are only 2.573 m away.

Actor correspondence is an explicitly offline evaluator association, using simulated actor boxes with 0.15 m padding. Those labels never enter navigation or safety. This establishes delayed risk recognition; it does not prove complete occlusion or that earlier recognition alone makes a mission feasible.

Evidence:

- `results/room-reserve/first-refusal-diagnostic-1/snapshot.json`
- `results/room-reserve/first-refusal-diagnostic-1/diagnostic.json`
- `results/room-reserve/visibility-diagnostic-1/observations.json`
- `results/room-reserve/visibility-diagnostic-1/audit.json`

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, using new output directories:

```bash
export PYTHONPATH="$PWD"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
.venv/bin/python -m pytest -q
# Full v12 pilot; deliberately retains all subsequent failures:
.venv/bin/python scripts/room_admission_mission.py --seed 34010000001 --beacon present --output results/room-admission/reproduce-full
# Bounded v13 development, recording and stopping on the first failure:
.venv/bin/python scripts/room_reserve_mission.py --seed 34010000000 --beacon absent --stop-on-safety-failure --output results/room-reserve/reproduce-cpu
```

Native Gazebo:

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_room_reserve_reproduce
.venv/bin/python scripts/room_reserve_mission.py --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output results/room-reserve/reproduce-native
```

Diagnostics and reporting:

```bash
.venv/bin/python scripts/diagnose_room_reserve.py --seed 34010000000 --output results/room-reserve/reproduce-refusal
.venv/bin/python scripts/probe_room_visibility.py --output results/room-reserve/reproduce-visibility
.venv/bin/python scripts/audit_room_visibility.py --input results/room-reserve/reproduce-visibility/observations.json --output results/room-reserve/reproduce-visibility/audit.json
.venv/bin/python scripts/report_room_admission.py results/room-admission/development-1 results/room-admission/development-2 results/room-admission/native-development-1 --output results/room-admission/development-summary.json
.venv/bin/python scripts/report_room_reserve.py results/room-reserve/development-1 results/room-reserve/native-development-1 --output results/room-reserve/development-summary.json
MPLCONFIGDIR=/tmp/echorescue-mpl .venv/bin/python scripts/plot_room_admission.py --output results/room-reserve/control-latency.png
```

The immutable experiment bundles preserve hashes and source copies; runtime bundles preserve result hashes. Exactly one physical reset is used per mission. `--resume` requires the exact recorded identity and cannot resume a run under changed source hashes.

## Next useful work

Add a provisional-risk state for newly observed/reacquired compact obstacles before waiting for confirmed surface motion. Retain uncertainty across visibility gaps, check the observation margin before committing to a crossing, and verify that static clutter does not generate persistent false motion alarms. Use the saved reacquisition sequence as a regression and repeat the existing static perception controls. In parallel, profile perception and route-planning outliers; backup selection is no longer the main timing cost. Full CPU/Gazebo development missions must pass the unchanged physical/task requirements before freezing a fresh qualification cohort or doing further PPO optimization.
