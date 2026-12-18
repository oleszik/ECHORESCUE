# V9 actual continuous-flight and reversal results

Frozen navigation stack: **600/600 CPU goals and 60/60 native Gazebo goals**, with 0 CPU and 0 native collisions.

| Scenario | CPU goals/200 | Native goals/20 | Native minimum body clearance |
|---|---:|---:|---:|
| continuous_reocclusion | 200 | 20 | 0.413 m |
| abrupt_reversal | 200 | 20 | 0.653 m |
| occluded_reversal | 200 | 20 | 0.496 m |

Minimum clearance after subtracting the 0.22 m drone radius: CPU 0.440 m, native 0.413 m. Native actor path error ≤0.024 m and displacement ≥1.600 m.

- continuous_reocclusion: every native case completed a mostly-hidden interval ≥1.84 s with ≥1.26 m actual net drone movement. Maximum cluster reacquisition delay after half-visible: 0.00 s. Longest completed measured-cluster absence per episode ranged 0.00–2.32 s.
- abrupt_reversal: every native case recorded ≥2 visible rapid reversals; measured reversal interval ≤0.28 s. Every case had a visible reversal within 2.21 m of the drone. Combined cases require a visible turn after the completed gap.
- occluded_reversal: every native case completed a mostly-hidden interval ≥3.40 s with ≥2.27 m actual net drone movement. Maximum cluster reacquisition delay after half-visible: 0.00 s. Longest completed measured-cluster absence per episode ranged 0.20–2.98 s.
- occluded_reversal: every native case recorded ≥2 visible rapid reversals; measured reversal interval ≤0.26 s. Every case had a visible reversal within 2.14 m of the drone. Combined cases require a visible turn after the completed gap.

The goal is active from the first step and every native trace is labelled navigation. No fixed survey hold or survey position servo is used. Safety may brake or wait. The displacement gate demonstrates flight during each gap; it does not prove nonzero velocity at every instant. Visibility means ≤25% to ≥50% of a sampled nearest face through real geometry, not complete invisibility or a LiDAR detection percentage. A prior confirmed cluster and post-gap confirmed cluster are audited with evaluator truth within 0.95 m XY. Persistent identity and hidden-motion inference are not established. Partial returns may sustain a track during a geometric visibility gap; post-gap confirmation alone does not demonstrate a new track.

All 147 control cycles with sensor age >0.35 s commanded zero safe velocity; maximum recorded age was 0.500 s. Safety recorded 659 best-effort cycles where its comfort target could not be met. One-second arrival settling reached 0.240 m displacement and 0.070 m/s speed. Zero observed collisions is finite-sample evidence, not a safety proof.

## Training and comparisons

- Candidate base: 90/90 goals, 0 collisions, 0 scenario audit failures, mean 160.58 steps.
- Candidate 2: 90/90 goals, 0 collisions, 0 scenario audit failures, mean 160.63 steps.
- Candidate 1: 90/90 goals, 0 collisions, 0 scenario audit failures, mean 160.97 steps.
- Candidate 0: 90/90 goals, 0 collisions, 0 scenario audit failures, mean 162.68 steps.

The selected V9 stack uses unchanged V8 PPO weights; none of the new fine-tunes improved development success or mean steps.
Selected candidate base. Three seeds each added 32,768 PPO transitions to V8 (360,448→393,216). Selection used separate development routes and required all scenario audits before ranking by goals, collisions and mean steps. Equal goal counts do not establish a success-rate advantage for new weights. Model and 33 source files froze before regressions and final cohorts. SHA256 `9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.

V9 uses 64×13 LiDAR samples, compared with V8 CPU 32×7 and native 48×5. Sparse-scan development reached goals but failed initial tracking; that evidence and source are retained. All V9 candidate comparisons use the same dense sensing. This experiment changes sensing as well as tasks, and does not isolate the effect of weights alone.

Static CPU regression with V9 dense scans: 100/100 goals, 0 collisions.

V6 moving CPU regression with V9 dense scans: 100/100 goals, 0 collisions.

V7 stress CPU regression with V9 dense scans: 90/90 goals, 0 collisions.

V8 surveyed CPU regression with V9 dense scans: 90/90 goals, 0 collisions.

All 660 holdout scenes have verified unavoided nominal 0.75 m/s route conflicts, and actor trajectories avoid static geometry. All 74 automated tests passed. Completed-run resumption preserved checkpoint and training-record bytes. Native traces record actual actor velocity, drone motion, safe commands and sensor age.

## Scope and next step

These are bounded, scripted box actors in a 10×10×4 m room, with quarter-turn scene rotations, random altitude/yaw, varied screen positions and bounded sensing faults. Actor motion is horizontal; vertical actor encounters are not covered. PPO remains a local follower of an A* measured map, backed by independent LiDAR motion safety. Physical actor schedules and visibility never enter control. V8 and earlier model/source and the original application are preserved.

Next: introduce longer sensor outages and harder hidden-motion changes with uncertainty-aware recovery, then repeat fresh gates before adding a second drone. Dense crowds, arbitrary occluders, heading drift, realistic acoustic propagation and real aircraft remain unqualified.

See [CONTINUOUS_V9.md](CONTINUOUS_V9.md) for commands, gate definitions and limits.

![Actual native motion and drone progress](results/continuous-v9-motion.png)


Two additional live GUI replays passed separately from the cold holdout, with completed gaps, drone movement and visible post-gap reversals. Five enclosing surfaces remained hidden across three server starts; live LiDAR, measured map, planned route and trail were observed. Evidence: `results/continuous-v9-live-verification.json`.

![Live V9 Gazebo demo](results/continuous-v9-live.png)
