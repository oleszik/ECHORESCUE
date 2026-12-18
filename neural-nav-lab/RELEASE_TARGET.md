# EchoRescue Navigation Lab — Simulation Release 1.0 target

This is a finite single-drone simulation release, not a real-aircraft release. Stop adding harder scenarios once the gates below pass. Multiple drones, crowds, realistic acoustic wave propagation and unrestricted localization/sensor loss are outside this release.

## Supported scope

- Ubuntu VM, existing ROS 2 Lyrical/Gazebo Jetty native multicopter plant, local CPU resources only.
- One drone, 10×10×4 m rooms, bounded static geometry and scripted horizontal moving obstacles. Nominal drone target speed ≤0.75 m/s and actor speed ≤0.55 m/s (native path driver bounded at 0.8 m/s).
- The existing sensor-built A* map, retained PPO local follower and independent safety logic. No ground-truth geometry, actor identity or future trajectory is provided to control.
- Native LiDAR and IMU; independently approximated acoustic first returns. Bounded pose bias/drift and working localization/IMU. LiDAR delivery outages are supported while acoustic sensing remains available.
- When both obstacle modalities are stale, command zero is required. Collision freedom against an actor approaching a fully blind stationary drone is not promised. Full joint-loss navigation is not a release requirement.

## Required work

Fix mission-progress stalls seen in the 14 retained V14 CPU failures (10 doorway, 4 double-crossing), preserving all collision, freshness, speed and emergency authority limits. Prefer requested mission velocity or safe waiting **only within the existing feasible candidate set**. Do not reduce clearance thresholds to obtain success. Development cases do not count toward release qualification.

## Final release gates — fixed before evaluation

Freeze model, controller sources, test harnesses and seeds before looking at final outcomes. A failed final cohort is retained and never reused to qualify a tuned revision.

1. Earlier-family CPU regression: 470 routes, comprising static 100, V6 100, V7 90, V8 90 and V9 90. At least 95% goals in each profile **and at least 90% in every individual family**, zero collisions and all command audits. The family condition prevents aggregate results hiding doorway failures.
2. Near-conflict/outage CPU: 90 routes, 30 each head-on, crossing-loss and screened approach; ≥95% overall, ≥90% per family, zero collisions and all audits.
3. Native near-conflict/outage: 60 flights, 20 per family; ≥95% overall, ≥90% per family, zero collisions, body clearance ≥0.1 m, actor path error ≤0.15 m and all audits.
4. Native retained-risk distributions: 20 **fresh** physical flights, 10 doorway and 10 double-crossing; ≥95% overall, ≥90% per family, zero collisions, body clearance ≥0.1 m, actor path error ≤0.15 m and all audits.
5. Native arrival settling: one second, no contact, drift ≤0.3 m and speed ≤0.2 m/s.
6. All automated tests, result-resumption integrity, frozen source/model/evidence checksums, installed-copy smoke test and original-application preservation must pass.

CPU regression bases: static 24000000000, V6 24010000000, V7 24020000000, V8 24030000000, V9 24040000000, using the established per-family counts (20/25/30/30/30). Near CPU base 24050000000, count 30. Near native base 24100000000, count 20. Doorway/double-crossing native base 24110000000, count 10. These are new seeds, separate from all V14 and development cohorts.

## Release and stop rule

On passing all gates, publish the immutable Simulation Release 1.0 model/controller bundle, make it the **lab** default, retain V10 and all previous models, document actual results/limits and provide CPU/Gazebo/TensorBoard commands. Original EchoRescue application and aircraft flight defaults stay unchanged. No additional scenario expansion is required for this release. If a gate fails, keep the prior default, document the specific blocker and use a new frozen cohort for the next revision.
