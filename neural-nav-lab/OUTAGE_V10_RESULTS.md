# V10 actual outage recovery results

Frozen stack: **600/600 CPU goals and 60/60 native Gazebo goals**, 0 CPU and 0 native collisions.

| Scenario | CPU goals/200 | Native goals/20 | Native min body clearance | Min completed stale interval | Max actor-track return delay |
|---|---:|---:|---:|---:|---:|
| short_outage | 200 | 20 | 0.581 m | 0.88 s | 0.69 s |
| long_outage | 200 | 20 | 0.409 m | 2.56 s | 0.74 s |
| hidden_turn_outage | 200 | 20 | 0.568 m | 2.40 s | 0.76 s |

Minimum clearance after subtracting the 0.22 m vehicle radius: CPU 0.610 m, native 0.409 m. Native actor path error ≤0.022 m and actor displacement ≥2.419 m.

Actual sensor age reached 3.26 s. All 1701 stale native control cycles commanded zero (0 violations). Independent audits of all 660 cold traces verified distinct fresh-scan confirmation and the speed ramp. Sensor timestamps were retained, physics continued and no free-space fallback was supplied.

- short_outage: maximum freshness-release delay after delivery resumed 0.69 s; every actor moved at least 0.030 m during its suppressed-delivery window. Native hidden/blinded rapid turns per case: minimum 0.
- long_outage: maximum freshness-release delay after delivery resumed 0.74 s; every actor moved at least 0.899 m during its suppressed-delivery window. Native hidden/blinded rapid turns per case: minimum 0.
- hidden_turn_outage: maximum freshness-release delay after delivery resumed 0.76 s; every actor moved at least 0.372 m during its suppressed-delivery window. Native hidden/blinded rapid turns per case: minimum 1.

One-second arrival settling reached 0.238 m drift and 0.073 m/s speed. Safety recorded 158 best-effort cycles where no candidate met its comfort target. A zero command does not imply instantaneous zero physical velocity; all collisions and clearances were checked while braking. Zero observed collisions is finite-sample evidence, not a safety proof.

## Training and matched controls

- Candidate base: 60/60 goals, 0 collisions, 0 audit failures, mean 153.83 steps.
- Candidate 0: 60/60 goals, 0 collisions, 0 audit failures, mean 153.98 steps.
- Candidate 1: 60/60 goals, 0 collisions, 0 audit failures, mean 154.27 steps.
- Candidate 2: 60/60 goals, 0 collisions, 0 audit failures, mean 157.63 steps.

Selected unchanged V9 PPO weights; none of the three fine-tunes improved development success or mean steps.
Three local CPU seeds each added 16,384 transitions (360,448→376,832), with a progressive task curriculum. All candidate comparisons used the same new recovery controller. Equal goal counts do not demonstrate a success-rate advantage from training.
The model and 38 source files froze before regression and cold gates. SHA256 `9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.

| Matched V9 weights, same 60 development routes | Goals | Collisions | New recovery-contract passes | Mean steps |
|---|---:|---:|---:|---:|
| recovery | 60/60 | 0 | 60/60 | 153.83 |
| legacy | 60/60 | 0 | 0/60 | 152.67 |

The new guard adds an explicit measured freshness requirement and command ramp. A legacy violation of that new contract is not an observed collision or proof of general unsafety. This matched control isolates the guard with identical V9 weights; it does not establish a success-rate improvement when both stacks reach all goals.

Static CPU regression using V10 recovery and dense scans: 100/100 goals, 0 collisions.

V6 moving CPU regression using V10 recovery and dense scans: 100/100 goals, 0 collisions.

V7 stress CPU regression using V10 recovery and dense scans: 90/90 goals, 0 collisions.

V8 surveyed CPU regression using V10 recovery and dense scans: 90/90 goals, 0 collisions.

V9 continuous/reversal CPU regression using V10 recovery and dense scans: 90/90 goals, 0 collisions.

All 660 nominal routes were independently checked for actor conflicts, and actor paths avoid static geometry. All 80 automated tests passed; completed-run resumption preserved checkpoint and training-record bytes. The original application and V9/earlier source and models remain preserved.

## Scope and next step

These are seeded LiDAR delivery outages in a bounded single-drone room, with IMU/localization still available and scripted horizontal actors. Outages start with the actor ahead, not at arbitrary imminent-contact configurations. The controller holds based on measured age, not the fault schedule; new motion-track history is built from fresh scans. Prior/post actor associations use evaluator truth within 0.95 m XY, not persistent semantic identity. The hidden turn must occur while sensor data is stale, during suppression, and at ≤25% sampled-face visibility through a physical screen.

PPO is a local follower of a measured A* map; the new independent guard is a conservative confidence heuristic. It does not infer intent or guarantee safety against an actor advancing onto a stationary blind drone. Full IMU failure, arbitrary outage timing, acoustic backup during these outages, realistic acoustic propagation, dense crowds and real aircraft remain unqualified. Earlier-family regressions here are CPU only.

Next: challenge outage recovery nearer active conflicts and evaluate acoustic backup against this stop-and-reacquire baseline before considering multiple drones.

Commands and exact protocol: [OUTAGE_V10.md](OUTAGE_V10.md).

![Actual native outage recovery](results/outage-v10-recovery.png)


Two additional GUI replays reached the goal without collision, each with a hidden blinded turn and passing control-trace audit. Stale, reacquiring, ramp and normal modes were observed. Five enclosing surfaces stayed hidden across three server starts. These replays are separate from the cold cohort. Evidence: `results/outage-v10-live-verification.json`.

![Live outage recovery demo](results/outage-v10-live.png)
