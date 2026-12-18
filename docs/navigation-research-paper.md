# Evidence-gated navigation for simulated indoor aerial search and rescue

## Abstract

We study a single-vehicle indoor navigation architecture that combines a learned local follower with measured-map planning and an independent command safety check. In a frozen simulator qualification, the selected stack reached the goal in 560 of 560 CPU trials and 80 of 80 Gazebo trials with zero observed collisions. A subsequent paired sensor study found that temporal confirmation reduced static warnings while suppressing body-contributed warnings. A separate OpenMP experiment verified a worker-team limit at the library boundary. Together these results motivate keeping navigation qualification, sensor diagnostics, and runtime reliability evidence distinct.

## System and evaluation

The Gymnasium backend uses a velocity-servo point mass for low-cost experiments. The native Gazebo backend uses a simulated quadrotor, native 3D LiDAR and IMU, with contact sensing for evaluation. The learned follower proposes local motion. The command check scores feasible alternatives against measured obstacles and applies freshness gates when LiDAR is unavailable. The evaluated release prefers feasible requested commands during normal operation and retains the prior recovery behavior. It reuses the V10/V8 PPO weights.

The release protocol froze scenario families, seeds, and acceptance gates before the cold cohort. It evaluated CPU cases from six profiles and native cases covering three near-conflict groups plus doorway and double-crossing controls. Body clearance, goal arrival, collisions, and command audit outcomes were recorded. The [release target](../neural-nav-lab/RELEASE_TARGET.md) and [qualification report](../neural-nav-lab/SIMULATION_RELEASE_1_RESULTS.md) specify the gates and cohorts.

## Results

| Evaluation | Outcome | Scope |
| --- | --- | --- |
| Frozen CPU navigation | 560/560 goals, zero observed collisions | Six bounded profiles |
| Frozen Gazebo navigation | 80/80 goals, zero observed collisions | Five native scenario groups |
| Independent command audit | 640/640 passed | Commands from the frozen cohorts |
| Temporal warning | Two-frame confirmation reduced static warnings from 13/16 to 8/16 and body-contributed warnings from 11/16 to 7/16 | One representative paired sensor condition |
| OpenMP worker cap | Explicit libgomp team changed from eight workers to one | Library probe with `OMP_THREAD_LIMIT=1` |

The [temporal-warning experiment](../neural-nav-lab/ROOM_TEMPORAL_CAUTION_RESULTS.md) evaluated four score variants on 3,456 paired eight-frame sequences. The representative condition used stationary viewpoints, 0.025 m range-noise standard deviation, and residual pose error up to 0.03 m per axis. The retained two-frame body warnings incurred up to 0.10 s added delay. Reduced static warnings came with missed body evidence, so the score stayed outside mission control.

The [thread-budget study](../reliability-research/thread-budget-v1/README.md) isolates the effect of explicit OpenMP team requests. System OpenCV continued to report eight threads under both policies. The partial campaign timing analysis identified gaps near watchdog interventions, but the scheduling and middleware contributions remain unresolved.

## Limitations

The cold navigation results apply to the stated simulator distributions, pose and sensing assumptions, and single-vehicle scenarios. The cold cohorts and the later room experiments evaluate different configurations. Zero observed collisions does not establish a general collision rate. The offline warning replay cannot predict the closed-loop trajectory after changed control actions, and the OpenMP probe does not establish a flight-reliability improvement. The original 1.0.0 regression recorded a startup failure at step 12 in the experimental geometry shield. The follow-up uses the strict face-history rule for risk retirement. Passing this replay does not establish moving-occupant coverage in complete missions.

## Reproducibility

The [public lab checkout](../neural-nav-lab/README.md) includes source, test code, small fixtures, model cards, and selected qualification evidence. The README lists the additional archived inputs required for the full suite. Study outputs include the [temporal score summary](../neural-nav-lab/results/room-temporal-caution/summary.json) and the [OpenMP probe results](../reliability-research/thread-budget-v1/probe-results.json).
