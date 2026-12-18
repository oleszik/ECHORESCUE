# Coordinated traffic/refuge navigation — 2 December 2026

**Hybrid: NOT QUALIFIED. 0/20 passed all gates; 3 observed collisions. Expected 20; complete: True.**

The validated static-room option, original moving-traffic default, model weights and all earlier rejected candidates remain preserved. Both new profiles are experimental and are not application defaults. No PPO training or weight update was performed.

## Actual frozen results

| Candidate | Recorded | Observed task/physical mission* | All gates | Collisions |
|---|---:|---:|---:|---:|
| Coordinated PPO v4 | 20 / 20 | 4 | 0 | 3 |
| Hybrid waypoint tracker v5 | 20 / 20 | 5 | 0 | 3 |

*The physical-mission column requires all independent coverage, entry, beacon, reset, freshness/speed, collision, actual-clearance, return, settling and deadline gates; it excludes the modeled command-clearance bound, the composite reported-pass flag, and the added requested-command 1e-8 interface check. The original actual-command speed/freshness audit still applies. It is not full qualification. A safe observed outcome does not turn an infeasible prediction into a valid certificate.

| Hybrid backend | Recorded | Observed task* | All gates | Collisions |
|---|---:|---:|---:|---:|
| cpu | 16 | 4 | 0 | 0 |
| native | 4 | 1 | 0 | 3 |

Worst hybrid actual body clearance: -0.020 m (gate 0.20 m). The evaluator retains the original 0.22 m collision radius and continuous relative swept collision checks.

Hybrid failed gates: reported_passed: 20, command_clearance: 14, returned: 7, mission_complete: 15, coverage: 10, search: 10, no_collision: 3, body_clearance: 3, moving_body_clearance: 3, coverage_accuracy: 1.

![Actual frozen benchmarks](experiments/room_refuge_hybrid_holdout_1/benchmark.png)

Independent raw-trace audit: 0 commands certified despite a finite modeled-bound violation, 517 explicitly flagged infeasible commands, and 0 requested speed-limit violations. This audits the recorded model values only; physical collision gates remain independent. All infeasible commands reject qualification. The coordinated v4 audit and every per-case bound failure remain included. The rejected v4 also has float32 normalization overruns at its strict 1e-8 requested-command interface tolerance; the audit records their exact maximum and separates overruns above 1e-6. Its frozen verdict is not relabeled, and its observed collisions independently block qualification.

## Implementation

The supplied floor plan now constrains interior walls and known portal centres. The declared room-task contract supplies a minimum 2.6 m portal width; random hidden clutter and moving-body truth remain excluded from navigation. Planned cell centres lie within a 0.75 m known-volume margin; the independent guard retains its 0.65 m hard bound and 0.75 m nominal clearance, applied once to the configured 10×10×4 m volume.

Registered compact moving returns are separated temporarily from persistent map occupancy; the original occupancy and observed-free arrays are not rewritten. Known floor-plan walls remain blocked. Immediate predicted actor occupancy constrains normal routes. Refuge transit uses static-map visibility plus time-aligned measured actor forecasts, rather than a timeless future actor overlay that can block an escape at the vehicle’s current cell. Unrelated map structure and unknown cells cannot be declared safe parking places.

The coordinator chooses observed-free lateral refuges, requires modeled transit and parking separation, waits, and requires three distinct fresh clear frames before resuming. It can follow receding traffic below measured flow speed. If no parking refuge exists, a repeatedly re-evaluated moving escape target must have an observed-free route and a >=0.85 m predicted transit margin; it earns no search completion. All actual commands still pass through the independent guard. Individual waits are reconsidered after 12 s; original per-leg and total mission deadlines continue without reset.

The physical adapters now distinguish the local tracking target from the unchanged mission goal. Near-goal centering cannot silently override refuge steering or its speed cap. CPU/native integration, solid-body contacts, relative swept collision evaluation, actual success position and one-reset mission accounting are retained. The guard sees only measured sensing/state and the declared volume, never the navigation goal, planner route, simulator boxes, actor identities or scripted trajectories.

### Controller composition and navigation semantics

The coordinated v4 candidate retains the original PPO velocity proposal. The separately tested hybrid v5 computes a waypoint-tracking command `0.8 × position error − 0.2 × estimated velocity` plus a frozen-PPO residual with norm <=0.025 (5% of the full 0.5 command cap). It is therefore a waypoint controller with a learned residual, not evidence of improved PPO weights. The combined request and traffic-following request are speed-limited before independent safety filtering.

Portal staging can advance after a measured, observed-free approach past its staging plane within the declared portal band; this never credits room entry. A safe refuge may serve as an inspection vantage only inside the assigned room, near the reached refuge, and after actual measured room coverage reaches 85%. That search dwell then holds its selected vantage. These are explicit navigation-semantic changes from fixed staging points, not relaxed room-search goals: actual evaluator entry, >=80% reference coverage, >=85% measured coverage, sensor beacon confirmations, ordered room completion, return and settling remain required. Every alternative-vantage event is recorded and independently rechecked.

## Frozen protocol and scope

Coordinated v4 CPU seeds: 33010000000–33010000007; native: 33010001000–33010001001. Hybrid v5 CPU seeds: 34010000000–34010000007; native: 34010001000–34010001001. Each scene is paired beacon present/absent: 16 CPU and 4 native missions per cohort. Sources, helpers, physical adapters, harnesses, tests, scene generator and PPO were fingerprinted before each cohort. No recorded failure is retried and no seed is replaced. These are separate candidates on different seeds; paired episodes are correlated and the comparison is not a paired statistical experiment.

Both use the unchanged moving-room provider: randomized/mirrored doors, five obstructing clutter solids and two continuously moving solid occupants at <=0.408 m/s. Gazebo uses VelocityControl and actual odometry, not drone/actor teleports. Truth enters only the simulator sensors and independent evaluator.

All 20 must pass every predeclared gate: zero collisions; one reset; three ordered rooms; >=85% measured and >=80% reference horizontal coverage; <=10 percentage points coverage overstatement; correct synthetic beacon result; stable home return within 0.65 m; >=0.20 m actual body/moving-body clearance; >=10 close-encounter steps; >=0.5 m actual actor displacement; native trajectory error <=0.15 m; original deadlines; and finite >=0.65 m issued-command bounds including hover. Only explicitly unknown zero-command freshness/reacquisition holds have a bound exception. Bounded and violated predictions cannot be disguised as unknown sensing. Horizontal coverage is not full-volume search or visual human recognition.

## Preserved development results

| Directory | Episodes | All gates | Collisions | Three-room return/settle, not aborted |
|---|---:|---:|---:|---:|
| development-1 | 1 | 0 | 0 | 0 |
| development-2 | 1 | 0 | 0 | 0 |
| development-3 | 1 | 0 | 0 | 0 |
| development-4 | 1 | 0 | 0 | 0 |
| development-5 | 1 | 0 | 0 | 0 |
| development-6 | 1 | 0 | 0 | 0 |
| hybrid-development-1 | 1 | 0 | 0 | 1 |
| hybrid-development-2 | 1 | 0 | 0 | 0 |
| hybrid-development-3 | 1 | 0 | 0 | 1 |
| hybrid-development-4 | 1 | 0 | 0 | 1 |
| hybrid-native-development-3 | 1 | 0 | 0 | 1 |
| native-development-3 | 1 | 0 | 0 | 0 |

Retained old failure seeds were used for development only. Source snapshots, identity records and rejected outcomes are preserved beside these runs. They are not fresh evidence.

## Software checks and reproducible commands

The complete regression suite passed 301 tests before the hybrid cohort: 41 coordinated-planning/adapter/acceptance checks and 23 hybrid tracking/vantage/acceptance checks supplement the earlier 237 checks. The independent physical cohorts, not software test counts, determine qualification. Quality logs and application-preservation checks are bundled.

From `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/room_refuge_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/room_refuge_hybrid_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/room_refuge_hybrid_holdout.py
PYTHONPATH=$PWD .venv/bin/python scripts/report_room_refuge.py
```

A failed cohort returns nonzero. Resume checks exact identities and skips recorded outcomes, including failures. Cold replay uses a fresh directory:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/room_refuge_hybrid_mission.py --seed 34010000000 --beacon both --output results/my-hybrid-cpu
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_refuge_hybrid_replay
.venv/bin/python scripts/room_refuge_hybrid_mission.py --backend native --seed 34010001000 --beacon both --output results/my-hybrid-native
```

Raw protocols, source snapshots, per-case gates, sensor/control telemetry, worker logs and verdicts are in `experiments/room_refuge_holdout_1` and `experiments/room_refuge_hybrid_holdout_1`. `independent-trace-audit.json` separates observed physical completion from modeled feasibility.

## Limitations and next step

The validated static profile remains the usable room-search model. Scripted slow solids, a supplied floor plan and this small correlated simulation cohort do not establish reliability for arbitrary crowds, unmodeled shapes, abrupt motion, severe occlusion or real flight.

Collision postmortem: 3/3 hybrid collisions occurred while hovering with no confirmed motion track. Fresh sensing can still contain an unconfirmed/merged/temporarily unseen obstacle. The guard reports the violated hold bound but its best-effort escape branch currently requires a confirmed track. This is a demonstrated safety blocker; navigation completion does not resolve it. Full per-collision state is in `collision-postmortem.json`.
This hybrid candidate is not promoted. Next: make an already infeasible hover trigger emergency action without requiring a confirmed motion track; preserve uncertainty for unconfirmed/lost obstacles, improve traffic feasibility, then assess a new frozen version on different untouched seeds. Do not relabel existing failures or claim a retrained PPO improvement.
