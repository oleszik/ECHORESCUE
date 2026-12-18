# V12 actual returning-obstacle results

Outcome: **rejected_return_gate**. V10 remains the qualified default for its original scope.

| Backend | Controller | Family | Goals | Collisions | Timeouts | Min body clearance | Audit passes |
|---|---|---|---:|---:|---:|---:|---:|
| cpu | v11 | head_on | 30/30 | 0 | 0 | 0.555 m | 30/30 |
| cpu | v11 | crossing_loss | 30/30 | 0 | 0 | 0.607 m | 30/30 |
| cpu | v11 | screened_approach | 30/30 | 0 | 0 | 0.581 m | 30/30 |
| cpu | v12 | head_on | 30/30 | 0 | 0 | 0.426 m | 30/30 |
| cpu | v12 | crossing_loss | 30/30 | 0 | 0 | 0.693 m | 30/30 |
| cpu | v12 | screened_approach | 30/30 | 0 | 0 | 0.546 m | 30/30 |
| native | v11 | head_on | 5/5 | 0 | 0 | 0.360 m | 5/5 |
| native | v11 | crossing_loss | 5/5 | 0 | 0 | 0.337 m | 5/5 |
| native | v11 | screened_approach | 5/5 | 0 | 0 | 0.469 m | 5/5 |
| native | v12 | head_on | 4/5 | 1 | 0 | -0.028 m | 5/5 |
| native | v12 | crossing_loss | 5/5 | 0 | 0 | 0.702 m | 5/5 |
| native | v12 | screened_approach | 4/5 | 1 | 0 | -0.036 m | 5/5 |

All 91 automated tests passed. Independent audits passed 210/210 executions. The V12 return guard intervened 958 native cycles; 86 were best-effort cycles without a candidate meeting its comfort target. This is not a collision-free safety proof.

Actual near returns (rapid actor reversal within 3 m after delivery resumed) occurred in 13/15 V12 native executions. Return-encounter timestamps and distances are retained separately. All 105 final worlds passed independent nominal-conflict and actor/static-clearance checks.

## What changed and what this establishes

The PPO weights, world distribution, native plant and acoustic backup are unchanged. V12 adds a separate measured-track veto and escape rollout after LiDAR freshness release. Timestamped motion history survives short holds; long gaps expire. Compact-object uncertainty is propagated through 1.8 s candidate rollouts. The guard can override a stop command when an approaching measured object would reach the held position. No actor labels, true trajectories or fault schedule are available to it. This is a controller revision, not a trained neural model improvement.

The original V11 crossing collision remains retained. A development replay of unchanged V11 also reached its goal, so that failure is not deterministic under asynchronous native sensor scheduling. A successful V12 replay alone does not establish repair. The paired final cohort uses fresh seeds with one accepted execution per controller/seed; no best-of-replays selection.

## Retained native failures

- v12 head_on seed 19110000000: collision at 10.54 s; LiDAR age 0.20 s, audit passed True.
- v12 screened_approach seed 19110000000: collision at 10.74 s; LiDAR age 0.20 s, audit passed True.

## Scope and next step

These are bounded single-drone tests with working IMU/localization, horizontal actors, finite LiDAR and approximate analytic acoustic first returns. Heuristic track bounds do not infer intent or certify arbitrary hidden motion, joint sensor failure, dense crowds, realistic wave propagation or real aircraft. The new source and all evidence are separate from V10/V11.

Next: inspect the retained new failure, revise on development cases and freeze again before a different untouched cohort. Keep V10 as default and one drone.

[Exact protocol and reproducible commands](RETURN_V12.md)

![Actual fixed-first-seed native trajectories](results/return-v12-comparison.png)
