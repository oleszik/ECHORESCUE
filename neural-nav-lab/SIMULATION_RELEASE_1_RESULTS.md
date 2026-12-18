# EchoRescue Simulation Release 1.0 — actual qualification

Outcome: **passed_simulation_release_gates**. The target and stop rule were fixed before this cohort.

| CPU profile | Goals | Collisions | Timeouts | Audits | Profile + family gates |
|---|---:|---:|---:|---:|---|
| static | 100/100 | 0 | 0 | 100/100 | True |
| v6 | 100/100 | 0 | 0 | 100/100 | True |
| v7 | 90/90 | 0 | 0 | 90/90 | True |
| v8 | 90/90 | 0 | 0 | 90/90 | True |
| v9 | 90/90 | 0 | 0 | 90/90 | True |
| near | 90/90 | 0 | 0 | 90/90 | True |

| Native group | Goals | Collisions | Min body clearance | Max arrival drift | Gate |
|---|---:|---:|---:|---:|---|
| near_head_on | 20/20 | 0 | 0.445 m | 0.257 m | True |
| near_crossing_loss | 20/20 | 0 | 0.364 m | 0.229 m | True |
| near_screened_approach | 20/20 | 0 | 0.287 m | 0.221 m | True |
| v6_doorway | 10/10 | 0 | 0.548 m | 0.213 m | True |
| v6_double_crossing | 10/10 | 0 | 0.644 m | 0.215 m | True |

All 112 automated tests passed. Independent command audits passed 640/640 executions. All 80 native worlds passed nominal-conflict/static-clearance validation before evaluation. Accepted executions were not retried or selected for better outcomes.

## What changed

V15 adds the requested mission command to the existing safety-scored candidate set, and prefers the closest feasible command only after normal LiDAR recovery has completed. Safe waiting can then beat unnecessary retreat while traffic passes. Reacquisition/ramp emergency selection, freshness limits, speed caps, rollout geometry and clearance thresholds remain unchanged. Infeasible requested commands are rejected. The policy still has no true actor paths, identities or obstacle geometry.

All 14 retained V14 failures reached the goal in development, without collision, but those selected failures are not release qualification. This release uses new seeds. PPO weights remain the retained V10/V8 weights: no new training improvement is claimed. The change is the interaction between the learned local follower and independent safety selection.

## CPU family detail

| Profile | Family | Goals | Collisions |
|---|---|---:|---:|
| static | connected_rooms | 20/20 | 0 |
| static | corridor | 20/20 | 0 |
| static | nested_deadend | 20/20 | 0 |
| static | vertical_gates | 20/20 | 0 |
| static | offset_rooms | 20/20 | 0 |
| v6 | crossing | 25/25 | 0 |
| v6 | approaching | 25/25 | 0 |
| v6 | doorway | 25/25 | 0 |
| v6 | double_crossing | 25/25 | 0 |
| v7 | stop_start | 30/30 | 0 |
| v7 | occluded_crossing | 30/30 | 0 |
| v7 | occluded_stop_start | 30/30 | 0 |
| v8 | varied_reveal | 30/30 | 0 |
| v8 | reoccluded_short | 30/30 | 0 |
| v8 | reoccluded_long | 30/30 | 0 |
| v9 | continuous_reocclusion | 30/30 | 0 |
| v9 | abrupt_reversal | 30/30 | 0 |
| v9 | occluded_reversal | 30/30 | 0 |
| near | head_on | 30/30 | 0 |
| near | crossing_loss | 30/30 | 0 |
| near | screened_approach | 30/30 | 0 |

## Release scope and stop rule

This is a finished **single-drone simulator release target**, not a real-aircraft certification. It covers the bounded rooms, scripted actors, sensor/pose assumptions and VM configuration in [RELEASE_TARGET.md](RELEASE_TARGET.md). Earlier-family static native flights, arbitrary joint sensor loss, localization failure, crowds, multiple drones and realistic acoustic propagation remain outside scope. Policy and safety logic share a process in the direct Gym backend; it is not process-fault isolation.

All declared cold gates passed. Package/install smoke checks and integrity verification complete the release; do not add harder scenarios as new mandatory release gates.

![Actual release results](results/simulation-release-1-summary.png)

## Installed release verification

The isolated installed copy passed all 112 tests and both explicit smoke routes (V6 doorway and near crossing-loss), with goals reached, zero collisions and passing command audits. The lab default was changed only after these checks; the original application defaults remain unchanged. An unfrozen smoke report writer initially raised a duplicate `family` keyword error after a successful route; the writer was corrected and both installed smoke checks rerun. The frozen controller and cold qualification were unchanged.

Two additional native GUI doorway replays reached their goals without collision and passed command audits. Three consecutive server starts retained five hidden room boundaries and zero visible enclosing surfaces; the LiDAR/map/route overlay was active. See [GUI verification data](results/simulation-release-1-live-verification.json). These repeated demonstration routes are separate from the 80 cold native cases.
