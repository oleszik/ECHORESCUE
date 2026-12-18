# V11 actual near-conflict comparison

Outcome: **rejected_near_conflict_gate**. V10 remains the qualified default within its original scope.

| Backend | Controller | Scenario | Goals | Collisions | Timeouts | Min body clearance | Audit passes |
|---|---|---|---:|---:|---:|---:|---:|
| cpu | stop_reacquire | head_on | 0/30 | 30 | 0 | -0.051 m | 30/30 |
| cpu | stop_reacquire | crossing_loss | 30/30 | 0 | 0 | 0.177 m | 30/30 |
| cpu | stop_reacquire | screened_approach | 0/30 | 30 | 0 | -0.052 m | 30/30 |
| cpu | acoustic_backup | head_on | 30/30 | 0 | 0 | 0.586 m | 30/30 |
| cpu | acoustic_backup | crossing_loss | 30/30 | 0 | 0 | 0.613 m | 30/30 |
| cpu | acoustic_backup | screened_approach | 30/30 | 0 | 0 | 0.549 m | 30/30 |
| native | stop_reacquire | head_on | 0/5 | 5 | 0 | -0.033 m | 5/5 |
| native | stop_reacquire | crossing_loss | 5/5 | 0 | 0 | 0.395 m | 5/5 |
| native | stop_reacquire | screened_approach | 0/5 | 5 | 0 | -0.034 m | 5/5 |
| native | acoustic_backup | head_on | 5/5 | 0 | 0 | 0.400 m | 5/5 |
| native | acoustic_backup | crossing_loss | 4/5 | 1 | 0 | -0.028 m | 5/5 |
| native | acoustic_backup | screened_approach | 5/5 | 0 | 0 | 0.527 m | 5/5 |

## Native backup failure evidence

- `crossing_loss` seed 18110000004: collision at 20.52 s, after LiDAR delivery resumed; outage ended at 7.88 s, control LiDAR age 0.12 s, mode `lidar`. The command-contract audit passed. This exposes a handoff/normal motion-avoidance limitation, not an acoustic freshness violation.

All 87 automated tests passed. All 210 executions were independently audited for modality freshness, backup command limits and LiDAR reacquisition/ramp rules. Audit compliance does not imply collision freedom.

These paired evaluations use identical frozen PPO weights; no new PPO training or learned acoustic policy is claimed. This compares LiDAR-only stop/reacquire with LiDAR plus acoustic emergency backup, not an acoustic-only full-flight navigation policy. Development revisions and CPU/native failures remain in `runs/conflict_v11`. Frozen controller sources and final evidence checksums are in `experiments/conflict_v11`.

The physical tests use native LiDAR, IMU, multicopter dynamics, contacts and relative swept collisions. Acoustics are independently simulated from current physical geometry, with noisy sparse cones, dropout and quantized time of flight. This is not a realistic wave-propagation validation. IMU/localization remain available. Failures here extend the tested scope beyond the earlier V10 qualification; that earlier result does not cover near-contact blindness.

A wider final cohort must be used for any revised controller. Do not tune on these final seeds. Before promotion, complete earlier-family regression and larger native qualification. Multiple drones and real flight remain deferred.

Next: debug post-recovery handoff and returning-actor avoidance using the retained failure as development evidence, then freeze a revised controller and test a new cold cohort. Do not promote this candidate or add a second drone yet.

[Reproducible commands and protocol](CONFLICT_V11.md)

![Actual first-seed native trajectories](results/conflict-v11-comparison.png)

![Retained native failure, gray is delivery outage](results/conflict-v11-failure.png)
