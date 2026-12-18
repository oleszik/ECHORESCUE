# V14 expanded qualification results

Outcome: **failed_expanded_v14_gates**. Frozen controller and PPO weights are unchanged.

| CPU profile | Goals | Collisions | Timeouts | Audits | Gate |
|---|---:|---:|---:|---:|---|
| static | 100/100 | 0 | 0 | 100/100 | True |
| v6 | 86/100 | 0 | 14 | 100/100 | False |
| v7 | 90/90 | 0 | 0 | 90/90 | True |
| v8 | 90/90 | 0 | 0 | 90/90 | True |
| v9 | 90/90 | 0 | 0 | 90/90 | True |

| Native family | Goals | Collisions | Timeouts | Min body clearance | Max arrival drift | Gate |
|---|---:|---:|---:|---:|---:|---|
| head_on | 20/20 | 0 | 0 | 0.351 m | 0.234 m | True |
| crossing_loss | 20/20 | 0 | 0 | 0.309 m | 0.234 m | True |
| screened_approach | 20/20 | 0 | 0 | 0.703 m | 0.219 m | True |

All 106 automated tests passed. Independently recomputed command audits passed 530/530 executions. The 60 new native worlds passed nominal-conflict and actor/static-clearance validation before execution. One execution per seed was accepted; failures were not retried for selection.

Earlier-family regression uses V14 with its independent acoustic sensor at the actual CPU world pose. The native plant uses physical LiDAR/IMU, contacts, motor/controller dynamics and independently approximated acoustic returns at current native positions. It does not feed true actor paths to control. No new PPO training or weights improvement is claimed.

## CPU family detail

| Profile | Family | Goals | Timeouts | Collisions |
|---|---|---:|---:|---:|
| static | connected_rooms | 20/20 | 0 | 0 |
| static | corridor | 20/20 | 0 | 0 |
| static | nested_deadend | 20/20 | 0 | 0 |
| static | vertical_gates | 20/20 | 0 | 0 |
| static | offset_rooms | 20/20 | 0 | 0 |
| v6 | crossing | 25/25 | 0 | 0 |
| v6 | approaching | 25/25 | 0 | 0 |
| v6 | doorway | 15/25 | 10 | 0 |
| v6 | double_crossing | 21/25 | 4 | 0 |
| v7 | stop_start | 30/30 | 0 | 0 |
| v7 | occluded_crossing | 30/30 | 0 | 0 |
| v7 | occluded_stop_start | 30/30 | 0 | 0 |
| v8 | varied_reveal | 30/30 | 0 | 0 |
| v8 | reoccluded_short | 30/30 | 0 | 0 |
| v8 | reoccluded_long | 30/30 | 0 | 0 |
| v9 | continuous_reocclusion | 30/30 | 0 | 0 |
| v9 | abrupt_reversal | 30/30 | 0 | 0 |
| v9 | occluded_reversal | 30/30 | 0 | 0 |

## Retained CPU failures

- v6 / doorway seed 22110000001: timeout after 1200 steps, final goal distance 5.760 m; audit passed True, emergency cycles 476.
- v6 / doorway seed 22110000002: timeout after 1200 steps, final goal distance 6.420 m; audit passed True, emergency cycles 414.
- v6 / doorway seed 22110000003: timeout after 1200 steps, final goal distance 6.662 m; audit passed True, emergency cycles 479.
- v6 / doorway seed 22110000007: timeout after 1200 steps, final goal distance 5.422 m; audit passed True, emergency cycles 544.
- v6 / doorway seed 22110000011: timeout after 1200 steps, final goal distance 6.477 m; audit passed True, emergency cycles 552.
- v6 / doorway seed 22110000015: timeout after 1200 steps, final goal distance 4.278 m; audit passed True, emergency cycles 502.
- v6 / doorway seed 22110000016: timeout after 1200 steps, final goal distance 6.602 m; audit passed True, emergency cycles 525.
- v6 / doorway seed 22110000017: timeout after 1200 steps, final goal distance 6.026 m; audit passed True, emergency cycles 546.
- v6 / doorway seed 22110000019: timeout after 1200 steps, final goal distance 7.271 m; audit passed True, emergency cycles 513.
- v6 / doorway seed 22110000021: timeout after 1200 steps, final goal distance 2.115 m; audit passed True, emergency cycles 523.
- v6 / double_crossing seed 22110000000: timeout after 1200 steps, final goal distance 4.796 m; audit passed True, emergency cycles 788.
- v6 / double_crossing seed 22110000001: timeout after 1200 steps, final goal distance 5.395 m; audit passed True, emergency cycles 726.
- v6 / double_crossing seed 22110000008: timeout after 1200 steps, final goal distance 2.316 m; audit passed True, emergency cycles 694.
- v6 / double_crossing seed 22110000013: timeout after 1200 steps, final goal distance 7.411 m; audit passed True, emergency cycles 715.

## Decision and limits

The expanded gate failed. V14 is not promoted; V10 remains the default within its original qualified scope. Initial V14 success remains valid for that smaller cohort, but does not cover these newly observed failures.

Earlier-family native flights, arbitrary joint sensor failure, realistic acoustic wave propagation, dense crowds and real flight remain unqualified. Direct Gym policy/shield logic is in one process and is not process-fault isolation. This follow-up does not broaden those limits.

Next: use the retained failed cases as development evidence, address safety-constrained progress/waiting in doorways and two-actor encounters, then evaluate a revised frozen controller on entirely new cohorts. Keep one drone.

[Fixed protocol and reproducible commands](V14_EXPANDED_PROTOCOL.md)

![Actual expanded results](results/v14-expanded-summary.png)
