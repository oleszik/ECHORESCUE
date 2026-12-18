# EchoRescue Navigation Research 1.0.0

This research snapshot packages the opt-in navigation laboratory and OpenMP thread-budget study. The existing application milestones and the historical Simulation Release 1.0 remain separate.

- The [navigation lab](../neural-nav-lab/README.md) includes PPO and Gazebo navigation, LiDAR outage recovery, and a native mission view.
- The [historical simulator qualification](../neural-nav-lab/SIMULATION_RELEASE_1_RESULTS.md) recorded 560 CPU and 80 native Gazebo goals with zero observed collisions in the bounded cohorts.
- The [temporal warning study](../neural-nav-lab/ROOM_TEMPORAL_CAUTION_RESULTS.md) documents the tradeoff between suppressing static warnings and retaining actor-hit evidence.
- The [OpenMP probe](../reliability-research/thread-budget-v1/README.md) showed an explicit eight-worker libgomp team capped at one. Flight reliability was outside the library probe's scope.
- The [technical paper](navigation-research-paper.md) brings together methods, evidence, and limitations.

The public snapshot includes selected figures and summaries. Model checkpoints, archived replay traces, and local environment files remain outside it. The public lab test selection passed all 562 cases. A full local run with the archived fixtures reported 761 passing tests and one pre-existing structural-surface startup certification failure. The [lab README](../neural-nav-lab/README.md) describes the runnable public tests and the archived inputs for the full suite.
