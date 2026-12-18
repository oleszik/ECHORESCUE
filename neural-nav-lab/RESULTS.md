# Executed benchmark results — 2026-11-24

The selected-model qualification is documented in [SELECTED_MODEL.md](SELECTED_MODEL.md). This file retains the initial implementation and pilot-training results.

All numbers below were produced locally on the inspected VM. Raw per-episode records are in `runs/*/evaluation_level*_safety*.json`.

## PPO obstacle-sensor comparison

Three policies, one training seed (0) per modality, equal 65,536-transition CPU budgets. Each was first trained for 32,768 steps, then resumed automatically. Levels 0/1/2 were evaluated on the same 30 scene seeds (10000–10029), with and without safety. Across both budgets, 1,080 evaluation episodes completed. Goal localization, velocity and IMU are available to every policy.

| Sensor | Level | Safety | Goals / 30 | Collisions / 30 | Mean return | Mean steps |
|---|---:|---|---:|---:|---:|---:|
| lidar | 0 | True | 7 | 0 | 17.16 | 193.7 |
| lidar | 0 | False | 7 | 0 | 17.16 | 193.7 |
| lidar | 1 | True | 7 | 2 | 17.61 | 183.1 |
| lidar | 1 | False | 6 | 4 | 15.58 | 173.5 |
| lidar | 2 | True | 3 | 5 | 14.57 | 183.5 |
| lidar | 2 | False | 3 | 10 | 11.08 | 147.6 |
| acoustic | 0 | True | 7 | 0 | 16.78 | 195.1 |
| acoustic | 0 | False | 7 | 0 | 16.80 | 195.1 |
| acoustic | 1 | True | 3 | 1 | 15.23 | 218.0 |
| acoustic | 1 | False | 3 | 3 | 13.92 | 203.5 |
| acoustic | 2 | True | 5 | 2 | 16.78 | 195.8 |
| acoustic | 2 | False | 2 | 9 | 10.48 | 162.8 |
| combined | 0 | True | 4 | 0 | 14.00 | 211.9 |
| combined | 0 | False | 4 | 0 | 14.01 | 211.9 |
| combined | 1 | True | 6 | 1 | 16.76 | 194.4 |
| combined | 1 | False | 6 | 4 | 14.88 | 172.2 |
| combined | 2 | True | 5 | 3 | 16.44 | 193.1 |
| combined | 2 | False | 4 | 7 | 12.77 | 164.1 |

The level-1 safety-enabled results are 7/30 goals for LiDAR, 3/30 for acoustic, and 6/30 for combined sensing. Collision counts are 2/30, 1/30 and 1/30 respectively. Most failures are timeouts. Combined sensing does not establish an advantage over LiDAR at this budget. One training seed and 30 paired scenes are insufficient for a general modality ranking. Safety ablations reuse policies trained with safety; they are not independently retrained policies.

At 32,768 steps, level-1 safety-enabled goal counts were 2/30 (LiDAR), 1/30 (acoustic), and 5/30 (combined). More training helped some metrics but did not produce a dependable navigator.

## Executed training and physical integration

- CPU: 196,608 total training transitions across three sensor policies; checkpoint resumption demonstrated for all three. All four curriculum levels were exercised during training.
- Gazebo: 512 physical PPO transitions completed, followed by automatic resumption from step 512 to 640. The initial physical training took 46.54 s; the 128-transition extension took 11.53 s. This is a pipeline test, not a trained physical navigation policy.
- Physical command smoke test: 30 steps in 3.77 s wall time; displacement (0.704, 0.002, 0.104) m. Native LiDAR returned 240 beams; minimum range 0.870 m; observations finite.
- ROS bridge/watchdog: received 15 clouds, 150 IMU messages and 75 odometry messages. Fresh command forwarding and stale-command stop both passed.
- ROS acoustic sensor: 24 messages received, 72 channels/message, all finite.
- Gazebo generated SDF passed `gz sdf -k` validation. Native quadrotor controller, motor models, sensors and local transport were exercised without cloud services.
- TensorBoard serves locally at `http://127.0.0.1:6006/`; event files include rewards, navigation outcomes and PPO losses.

## Tests and preservation

- Lab tests: 12 passed. Covers all three Gymnasium contracts, seeded repeatability, modality isolation, acoustic time of flight, swept collision, timeout/reset behavior, curriculum, safety faults, checkpoint resumption, corruption fallback and run-configuration rejection.
- Existing application initial sandbox run: 737 passed, 25 failed, 2 skipped, 61 subtests passed. Failures included unavailable Node, prohibited sockets/writes and incorrect working-directory assumptions in this invocation.
- All six test files containing those failures were rerun from the actual repository root with the bundled Node executable and local socket permission: 96 passed, 24 subtests passed. The complete suite was not rerun a second time.
- Preservation fingerprints: all 364 original tracked application files and 13 original workspace research files are unchanged. Existing uncommitted application work was preserved. The repository addition is a new isolated `projects/neural_navigation` directory.

## Debugging and remaining limitations

- Fixed Gazebo LiDAR returns from the drone itself by separating sensor visibility masks from drone visuals. Added motor-controller warm-up to avoid interpreting startup spin-up as steady flight.
- Blocking Gazebo transport requests in the sensor callback process caused repeated training timeouts. A separate service worker resolved the observed failure; the final physical run and resume completed. Exclusive control/stepping ownership is required.
- Fast training uses a velocity-servo surrogate. Physical PPO uses the generated native quadrotor but has only a 640-step smoke-training budget. No transfer qualification or physical ablation benchmark was performed.
- Physical episodes reuse a generated scene. Physical resets reposition and warm the model; they do not certify restoration of every physics state. Generate/relaunch seeds to randomize physical scenes. CPU resets randomize scenes automatically.
- Physical GPU LiDAR runs with the VM graphics stack. No CUDA acceleration is available. EGL printed software-rendering warnings, but native sensor data and the physical tests succeeded.
- Acoustic propagation is an approximate cone/ray model, with no full wave physics. Policy IMU input uses specific force; the CPU surrogate keeps attitude fixed. A relative target/localization estimate is assumed.
- Sparse-sensor safety can still collide. It is not a formal safety guarantee. The separate ROS watchdog covers the ROS command path; direct Gym control uses the shield in its own process.
- Policies remain weak and single-seed. Longer multi-seed studies, reachability-certified maps, richer acoustics, full physical reset validation and independently retrained ablations remain future work. Multi-drone operation was intentionally not started.
- No root package installation or paid cloud service was necessary. Local socket services require permission outside the restricted execution sandbox.

![Training and evaluation](results/training-comparison.png)

![Combined-sensor trajectory](results/combined-trajectory.png)
