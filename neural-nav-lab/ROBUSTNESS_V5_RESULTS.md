# V5 actual qualification results

Frozen planner-assisted PPO passed: **1000/1000 CPU goals and 100/100 native Gazebo goals**, zero observed collisions.

| Layout | CPU goals /200 | CPU collisions | Native goals /20 | Native collisions |
|---|---:|---:|---:|---:|
| connected_rooms | 200 | 0 | 20 | 0 |
| corridor | 200 | 0 | 20 | 0 |
| nested_deadend | 200 | 0 | 20 | 0 |
| vertical_gates | 200 | 0 | 20 | 0 |
| offset_rooms | 200 | 0 | 20 | 0 |

Selected fine-tuning seed: 2. Each seed added 65,536 PPO transitions to the preserved V4 model, ending at 262,144 cumulative transitions. Selection used 100 separate development routes per seed, before either holdout. Model SHA256: `9203b9c8c23067010828e62c2b9953d9ec81c63b78c1c0f194929fa61e6bd87b`.

Arrival settling: maximum one-second displacement 0.222 m; maximum final speed 0.045 m/s. All native trials used fresh servers and actual native LiDAR/IMU/multicopter dynamics.

Zero observed collisions does not establish zero underlying risk. Under an independent-trial binomial assumption, the approximate one-sided 95% upper rate for zero events is 3/N: 0.3% on CPU and 3% in native trials. Shared procedural families and paired seed patterns mean these bounds should be treated as illustrative. These are samples from bounded procedural families, rather than arbitrary buildings.

The global route comes from sensor mapping and A*. PPO supplies local waypoint tracking. No obstacle boxes or evaluator witnesses enter the runtime agent. The combined-fault contract includes random initial headings over the full circle, per-axis position bias up to 0.06 m plus bounded random walk up to 0.03 m, 0–2 buffered LiDAR scans of delay (nominally 0–0.2 s at 10 Hz), 0.025 m range noise and 4% ray dropout. The protocol expresses injected delay in nominal seconds, while the implementation buffers scans by count; irregular native intervals can change elapsed delay, so measured total ages are reported. Delayed clouds are registered to estimated measurement-time poses and motion-compensated for safety. Native commands and odometry are transformed between body and world frames. Attitude, velocity and goal estimates have no added estimation error; heading-estimate errors, unbounded SLAM drift, moving obstacles, real acoustic effects, real flight and multiple drones remain unqualified.

See [ROBUSTNESS_V5.md](ROBUSTNESS_V5.md) for commands, data splits and criteria. The original application and qualified V3 and V4 bundles remain preserved. The complete per-trial traces, candidate scores and protocol are in `runs/robustness_v5/`; compact evidence is also bundled with `models/planner_ppo_v5/`.

Measured maximum position errors: CPU 0.119 m; native 0.112 m. Maximum scan age: CPU 0.200 s; native 0.600 s (native includes sensor timing on top of injected delay). Native control cycles above the 0.35 s acceptance limit: 178; these trigger braking rather than accepting stale navigation input. Maximum unbracketed scan-pose gap: 0.000 s.

![Observed results](results/robustness-v5-qualification.png)

![Actual native trajectories](results/robustness-v5-paths.png)


## Development candidate selection

| Seed | Goals /100 | Collisions | Mean steps |
|---|---:|---:|---:|
| 2 | 100 | 0 | 87.68 |
| 1 | 100 | 0 | 88.59 |
| 0 | 98 | 0 | 108.17 |

Seed 0 had two development timeouts; all candidate data is retained. Selection was frozen before either final cohort.


Automated verification: 41 tests passed. The four native body/world frame probes passed. No-op checkpoint recovery preserved completed training evidence; original application/workspace fingerprints remain unchanged.


## Development policy-weight ablation

Both policies use the new V5 adapter. This isolates policy weights, not adapter improvements. These routes are separate from final qualification.

| Weights | Fault stage | Goals /50 | Collisions | Mean steps |
|---|---:|---:|---:|---:|
| V4 | 0 | 50 | 0 | 84.70 |
| V4 | 1 | 50 | 0 | 87.22 |
| V4 | 2 | 50 | 0 | 89.76 |
| V4 | 3 | 50 | 0 | 85.34 |
| V5 | 0 | 50 | 0 | 89.02 |
| V5 | 1 | 50 | 0 | 87.18 |
| V5 | 2 | 50 | 0 | 87.58 |
| V5 | 3 | 50 | 0 | 84.78 |

Stages: 0 noise only; 1 adds random heading; 2 adds position bias/walk; 3 adds delayed scans. Both weight sets scored 50/50 in every stage. This small comparison shows no success-rate benefit from fine-tuning. Combined-fault mean steps were 85.34 for V4 weights and 84.78 for V5 weights; this small difference is not evidence of a statistically established improvement. The frame conversions and time-registered sensing are the main newly qualified capability.
