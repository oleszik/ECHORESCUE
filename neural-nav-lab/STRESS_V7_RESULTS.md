# V7 actual stop/start and occlusion results

The frozen system reached **900/900 CPU goals and 90/90 native Gazebo goals**, with zero collisions in both cohorts.

| Scenario | CPU goals/300 | Native goals/30 | Native minimum clearance |
|---|---:|---:|---:|
| stop_start | 300 | 30 | 0.406 m |
| occluded_crossing | 300 | 30 | 0.400 m |
| occluded_stop_start | 300 | 30 | 0.461 m |

Minimum measured moving-body clearance after subtracting the 0.22 m vehicle radius: CPU 0.409 m, native 0.400 m. Native path error reached 0.014 m; every actor moved at least 3.600 m from its initial position.

Every scheduled native trial recorded at least 17 actual stop samples and 36 actual restart samples. All occluded native cases began at ≤0% sampled nearest-face visibility, later reached ≥100%, and had at least 17 control samples with less than 50% visibility. Visibility is geometric face sampling through real static geometry; it is not a noisy LiDAR-beam detection score. Native actor velocities come from odometry, not the scripted reference.

Arrival settling: maximum 0.220 m displacement and 0.071 m/s speed after one second. Sensor age reached 0.420 s; all 11 stale control cycles commanded zero safe velocity. Safety recorded 2128 best-effort cycles where no candidate met its comfort target. Zero observed collisions is finite-sample evidence, not a safety proof.

## Training and comparisons

- Candidate 1: 90/90 development goals, 0 collisions, mean 171.57 control steps.
- Candidate 0: 90/90 development goals, 0 collisions, mean 172.09 control steps.
- Candidate base: 90/90 development goals, 0 collisions, mean 172.80 control steps.
- Candidate 2: 90/90 development goals, 0 collisions, mean 173.23 control steps.

Selected candidate: 1. Three seeds each added 32,768 PPO transitions to V6 (294,912→327,680). All four development candidates, including V6, succeeded on 90/90 routes; the new weights therefore do not establish a success-rate advantage. Selection used the predeclared mean-step tie-breaker. The model and 25 source files froze before final cohorts. Model SHA256: `638d6230d0ef4ebb0570fefddf0f7a7a61217df5d88129c4c468dd9e2e5cee08`.

Old static layouts (CPU regression): 99/100 goals and 0 collisions.

V6 moving scenarios (CPU regression): 100/100 goals and 0 collisions.

Every holdout actor trajectory was checked against an unavoided nominal 0.75 m/s flight; all 900 CPU and 90 native routes conflict. Actor trajectories were also checked against static geometry. The completed-run resume test preserved checkpoint bytes and training evidence. The automated suite passed 65 tests.

PPO remains a local waypoint follower. A* uses measured occupancy; independent safety estimates motion from LiDAR with its own tracker. True actor schedules, visibility and odometry-based audit metrics are confined to world driving and evaluation. Physical screens cause actual LiDAR occlusion. Controllers receive no script phase, actor identities or simulator obstacle map.

## Scope, reproduction and next step

These results cover three bounded scenario families with compact scripted actors and a fixed screen pattern randomized by rotation, height, sensing faults and motion schedules. Initial occlusion and stop/restart behavior are tested; arbitrary long re-occlusion, sudden pursuit, dense crowds, heading-estimation error, realistic acoustics, real aircraft and multiple drones remain unqualified. Training and evaluation use local VM resources only.

See [STRESS_V7.md](STRESS_V7.md) for commands, splits and gates. V3–V6 and the original application are preserved.

Next: vary reveal distance and re-occlusion duration, add abrupt reversals and longer sensor outages, and repeat fresh gates before adding a second drone.

![Native speed and visibility](results/stress-v7-motion.png)

Two additional live GUI replays reached the goal without collision and recorded actual stop/restart behavior. Five enclosing surfaces remained hidden across two physics restarts; measured LiDAR, route, trail and motion overlays were present. Evidence: `results/stress-v7-live-verification.json`.

![Live V7 Gazebo demo](results/stress-v7-live.png)
