# V13 actual returning-obstacle results

Outcome: **rejected_escape_gate**. V10 remains the qualified default for its original scope.

| Backend | Controller | Family | Goals | Collisions | Timeouts | Min body clearance | Audit passes |
|---|---|---|---:|---:|---:|---:|---:|
| cpu | v11 | head_on | 30/30 | 0 | 0 | 0.381 m | 30/30 |
| cpu | v11 | crossing_loss | 30/30 | 0 | 0 | 0.327 m | 30/30 |
| cpu | v11 | screened_approach | 30/30 | 0 | 0 | 0.248 m | 30/30 |
| cpu | v13 | head_on | 30/30 | 0 | 0 | 0.130 m | 30/30 |
| cpu | v13 | crossing_loss | 30/30 | 0 | 0 | 0.621 m | 30/30 |
| cpu | v13 | screened_approach | 30/30 | 0 | 0 | 0.221 m | 30/30 |
| native | v11 | head_on | 5/5 | 0 | 0 | 0.330 m | 5/5 |
| native | v11 | crossing_loss | 5/5 | 0 | 0 | 0.600 m | 5/5 |
| native | v11 | screened_approach | 5/5 | 0 | 0 | 0.334 m | 5/5 |
| native | v13 | head_on | 5/5 | 0 | 0 | 0.628 m | 5/5 |
| native | v13 | crossing_loss | 4/5 | 1 | 0 | -0.061 m | 5/5 |
| native | v13 | screened_approach | 5/5 | 0 | 0 | 0.178 m | 5/5 |

All 98 automated tests passed. Independent audits passed 210/210 executions. The V13 return guard intervened 1032 native cycles; 105 were best-effort cycles without a candidate meeting its comfort target. This is not a collision-free safety proof.

Actual near returns (rapid actor reversal within 3 m after delivery resumed) occurred in 14/15 V13 native executions. Return-encounter timestamps and distances are retained separately. All 105 final worlds passed independent nominal-conflict and actor/static-clearance checks.

## What changed and what this establishes

The PPO weights, world distribution, native plant and acoustic backup are unchanged. V13 adds a separate measured-track veto and escape rollout after LiDAR freshness release. Timestamped motion history survives short holds; long gaps expire. Compact-object uncertainty is propagated through 1.8 s candidate rollouts. Signed box distance distinguishes penetration depths; best-effort selection first maximizes minimum signed clearance and then breaks ties using terminal clearance. The prior nonnegative-distance V12 failure is retained separately and is now development evidence. The reproducible synthetic regression selects command [-0.5, 0, 0] toward the approaching envelope with V12, versus [0, 0.5, 0] laterally with V13; this verifies the scoring correction, not a physical safety proof. The guard can override a stop command when an approaching measured object would reach the held position. No actor labels, true trajectories or fault schedule are available to it. This is a controller revision, not a trained neural model improvement.

The original V11 crossing collision remains retained. A development replay of unchanged V11 also reached its goal, so that failure is not deterministic under asynchronous native sensor scheduling. A successful V13 replay alone does not establish repair. The paired final cohort uses fresh seeds with one accepted execution per controller/seed; no best-of-replays selection.

## Earlier-family CPU regressions

- static: 22/22 goals, 0 collisions (100 planned).
- v6: 44/44 goals, 0 collisions (100 planned).
- v7: 22/22 goals, 0 collisions (90 planned).
- v8: 26/26 goals, 0 collisions (90 planned).
- v9: 15/15 goals, 0 collisions (90 planned).

Complete earlier-family regression gate passed: False. These are fresh CPU cases with the V13 guard and dense scans; earlier-family native qualification is separate.

Reproduce from the lab directory:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/regress_escape.py --profile static --model models/planner_ppo_v10/model.zip --seed 20200000000 --out runs/escape_v13/static_regression.json
PYTHONPATH=$PWD .venv/bin/python scripts/regress_escape.py --profile v6 --model models/planner_ppo_v10/model.zip --seed 20210000000 --out runs/escape_v13/v6_regression.json
PYTHONPATH=$PWD .venv/bin/python scripts/regress_escape.py --profile v7 --model models/planner_ppo_v10/model.zip --seed 20220000000 --out runs/escape_v13/v7_regression.json
PYTHONPATH=$PWD .venv/bin/python scripts/regress_escape.py --profile v8 --model models/planner_ppo_v10/model.zip --seed 20230000000 --out runs/escape_v13/v8_regression.json
PYTHONPATH=$PWD .venv/bin/python scripts/regress_escape.py --profile v9 --model models/planner_ppo_v10/model.zip --seed 20240000000 --out runs/escape_v13/v9_regression.json
```


## Retained native failures

- v13 crossing_loss seed 20110000002: collision at 16.04 s; LiDAR age 0.24 s, audit passed True.

## Scope and next step

These are bounded single-drone tests with working IMU/localization, horizontal actors, finite LiDAR and approximate analytic acoustic first returns. Heuristic track bounds do not infer intent or certify arbitrary hidden motion, joint sensor failure, dense crowds, realistic wave propagation or real aircraft. The new source and all evidence are separate from V10/V11.

Next: inspect the retained new failure, revise on development cases and freeze again before a different untouched cohort. Keep V10 as default and one drone.

[Exact protocol and reproducible commands](ESCAPE_V13.md)

![Actual fixed-first-seed native trajectories](results/escape-v13-comparison.png)
