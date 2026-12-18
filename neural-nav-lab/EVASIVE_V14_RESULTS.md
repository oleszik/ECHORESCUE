# V14 actual emergency-handoff results

Outcome: **passed_initial_evasive_gate**. V10 remains the qualified default within its original scope.

| Backend | Family | Goals | Collisions | Timeouts | Min body clearance | Audit passes |
|---|---|---:|---:|---:|---:|---:|
| cpu | head_on | 30/30 | 0 | 0 | 0.567 m | 30/30 |
| cpu | crossing_loss | 30/30 | 0 | 0 | 0.184 m | 30/30 |
| cpu | screened_approach | 30/30 | 0 | 0 | 0.743 m | 30/30 |
| native | head_on | 5/5 | 0 | 0 | 0.775 m | 5/5 |
| native | crossing_loss | 5/5 | 0 | 0 | 1.017 m | 5/5 |
| native | screened_approach | 5/5 | 0 | 0 | 0.809 m | 5/5 |

All 103 automated tests passed. Independent command audits passed 105/105 cold executions. Native emergency avoidance was active for 2117 control cycles. Emergency commands exceeded the normal navigation recovery cap on 1102 native cycles, each covered by the independent emergency-source audit. Actual near post-outage reversals occurred in 15/15 native cases (within 3 m). All 105 worlds passed nominal-route conflict and actor/static-clearance validation.

Native actor path error ≤0.048 m; one-second arrival settling drift ≤0.215 m and speed ≤0.054 m/s. Arrival hold collisions: 0.

Mean native flight time 32.7 s (maximum 42.8 s); mean path length 18.9 m, 2.49× the straight-line lower bound. The controller is conservative and can make substantial detours; these are not efficiency-optimal routes.

## Controller change and interpretation

The normal A*/PPO follower still confirms three distinct fresh LiDAR scans and ramps its speed after reacquisition. The independent emergency channel can use fresh measured LiDAR (≤0.35 s, command norm ≤0.5) or fresh acoustic returns (≤0.2 s, norm ≤0.4) to continue lateral evasion during normal holds/ramping. Both stale, or invalid pose/velocity, commands zero. Signed candidate distance ranks overlap depth instead of tying all unsafe candidates at zero. Confirmed motion excludes stationary wall fragments from LiDAR emergency activation.

This deliberately changes the command contract for emergency movement. It does not claim compliance with the older requirement to stop during every LiDAR reacquisition. The separate auditor checks emergency modality/freshness/cap and normal navigation recovery independently. Contacts, collision sweeps and measured clearances remain unchanged. No outage schedule, actor identity, true path or world boxes are read by control.

PPO weights remain unchanged; no new neural training improvement is claimed. V12 and V13 failures remain frozen and documented. The V14 development replays used those failures for debugging, while these final seeds are new. This is a single-candidate fresh cohort; rates from earlier different cohorts are not a paired causal comparison. One accepted execution per seed includes failures, with no best-of-replays selection.

## Scope and next step

These remain bounded single-drone rooms with horizontal scripted actors, working pose/IMU and approximate analytic acoustic first returns. Finite sensors and heuristic motion envelopes do not establish safety for arbitrary joint failures, localization loss, dense crowds, realistic acoustic propagation or real aircraft. Initial success is finite-sample evidence, not a safety proof. Earlier-family regression and larger native qualification are required before changing the default. In this direct Gym backend, policy and shield share a process: independent control logic does not provide process fault isolation. The existing separate ROS watchdog belongs to the ROS command path; this revision has not been qualified on that path.

Next: expand native qualification and run earlier-family regressions for V14 before default promotion; then inject joint acoustic/LiDAR faults.

[Exact protocol and commands](EVASIVE_V14.md)

[Rejected V12 evidence](RETURN_V12_RESULTS.md) · [Rejected V13 evidence](ESCAPE_V13_RESULTS.md)

![Actual fixed-first-seed native trajectories and control traces](results/evasive-v14-recovery.png)


Opt-in research runtime and viewer (run from the lab directory):

```bash
PYTHONPATH=$PWD .venv/bin/python -m echorescue_nav.evasive_model
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH GZ_PARTITION=echorescue_evasive_v14_live QT_QPA_PLATFORM=xcb
.venv/bin/python scripts/gazebo_evasive_live.py
```


Two additional GUI replays reached the goal without collision and passed emergency/normal command audits. Five enclosing surfaces remained hidden over three server starts, with the actual LiDAR map/route overlay and an emergency label observed. These replays are separate from the cold cohort.

![Additional live replay](results/evasive-v14-live.png)
