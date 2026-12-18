# V4 actual qualification results

Frozen planner-assisted PPO passed: **1000/1000 CPU goals and 100/100 native Gazebo goals**, zero observed collisions.

| Layout | CPU goals /200 | CPU collisions | Native goals /20 | Native collisions |
|---|---:|---:|---:|---:|
| connected_rooms | 200 | 0 | 20 | 0 |
| corridor | 200 | 0 | 20 | 0 |
| nested_deadend | 200 | 0 | 20 | 0 |
| vertical_gates | 200 | 0 | 20 | 0 |
| offset_rooms | 200 | 0 | 20 | 0 |

Selected fine-tuning seed: 0. Each seed added 65,536 PPO transitions to the preserved V3 model, ending at 196,608 cumulative transitions. Selection used 100 separate development routes per seed, before either holdout. Model SHA256: `d33d4ed570a77a636e4592fd7f14a23cb2c3d2dd1a78bc5db300c0fe65f047e1`.

Arrival settling: maximum one-second displacement 0.196 m; maximum final speed 0.044 m/s. All native trials used fresh servers and actual native LiDAR/IMU/multicopter dynamics.

Zero observed collisions does not establish zero underlying risk. For zero events, the approximate one-sided 95% upper rate is 3/N: 0.3% on CPU and 3% in native trials. These are samples from bounded procedural families, rather than arbitrary buildings.

The global route comes from sensor mapping and A*. PPO supplies local waypoint tracking. No obstacle boxes or evaluator witnesses enter the runtime agent. Additional dense range noise was 0.025 m standard deviation, with 4% ray dropout. Exact localization, fixed native heading, static box geometry and no additional transport delay remain limitations. Moving obstacles, localization drift, delay robustness, dynamic attitude randomization, real acoustic effects and real flight have not been qualified.

See [GENERALIZATION_V4.md](GENERALIZATION_V4.md) for commands, data splits and criteria. The original application and qualified V3 remain preserved. The complete per-trial traces, candidate scores and protocol are in `runs/generalization_v4/`; compact evidence is also bundled with `models/planner_ppo_v4/`.

![Observed results](results/generalization-v4-qualification.png)

![Actual native trajectories](results/generalization-v4-paths.png)
