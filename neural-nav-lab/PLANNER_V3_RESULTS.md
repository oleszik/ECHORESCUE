# Planner-assisted PPO navigation v3

**Passed the new detour acceptance gates.** This system builds an occupancy map from sensor returns, plans a route with A*, and supplies local waypoints to a trained PPO follower. The independent predictive shield remains active. Global route choice is classical planning; it is not an end-to-end neural route planner.

## Final results

Each obstructed family has a blocked direct start-to-goal segment and a separately verified feasible route. The evaluator keeps that route as a witness; it is never supplied to the mapper, planner or policy. The open family is a control.

| Family | CPU goals /100 | CPU collisions | Gazebo goals /6 | Gazebo collisions |
|---|---:|---:|---:|---:|
| open | 100 | 0 | 6 | 0 |
| blocks | 100 | 0 | 6 | 0 |
| barrier | 100 | 0 | 6 | 0 |
| doorway | 100 | 0 | 6 | 0 |
| u_trap | 100 | 0 | 6 | 0 |

CPU: 500/500 goals, 0/500 collisions. Native Gazebo: 30/30 goals, 0/30 collisions. Zero observed collisions is not a collision-free guarantee. The native study is a small pilot; confidence intervals are in the model card.

Final CPU scene IDs were 3000000000–3000000099; native IDs were 3100000000–3100000005, across five families. Training scene IDs were below 2147483648. The frozen candidate was chosen on separate development scenes before these evaluations. The thresholds were CPU ≥90% success per family and ≥95% overall, with ≤2% observed collisions per family; native ≥27/30 goals, at least 5/6 per family, and zero collisions.

## Mapping and control

- The mapper accepts only measured ray directions/ranges, localized pose, a target estimate, and the known room geofence. It does not accept obstacle boxes, evaluator witnesses, scene-family labels or a ground-truth obstacle map.
- Persistent 3D grid: 0.25 m cells, 0.65 m configured clearance plus 0.10 m discretization buffer. Static occupied cells are retained; unknown cells are traversable with extra cost. Sensor updates occur every 5 policy steps; A* replans every 10 steps or when its path becomes blocked. Lookahead waypoints are limited to 1.4 m and checked against the sensor map.
- The PPO follower receives the waypoint-relative goal, velocity, specific force and the original LiDAR features. CPU safety/mapping use an additional 226-ray noisy scan. Native Gazebo uses its actual 240-beam GPU LiDAR, IMU and odometry; sensor points are transformed using measured attitude. No analytic LiDAR fallback is used in native trials.
- The CPU model remains a velocity-servo surrogate. Native tests use the generated physical quadrotor and Gazebo MulticopterVelocityControl, half-speed action scaling and the previously documented final-approach controller. All native trials start fresh physics servers; the incomplete native reset path is not used.

## Training actually executed

- 30000 synthetic goal/velocity states labelled by a proportional tracking rule,30 behavior-cloning epochs. Sensor feature distractors are included; labels do not use obstacle geometry.
- 65536 PPO transitions on all-heading local targets with progressive small clutter, followed by 65536 PPO transitions on sensor-planned detours. Final selected model:131072 PPO transitions, training seed0.
- Detour curriculum completed episode counts: {'blocks': 249, 'barrier': 236, 'doorway': 259, 'u_trap': 160}. Each of the four workers changed family every 4096 steps: blocks → broad barrier → offset doorway → U-trap.
- CPU-only Torch,2 threads, 4 environments,256 rollout steps per worker, batch 128, 5 PPO epochs,learning rate 1e-4,target KL 0.025, 64×64 MLP. The initial Gaussian log standard deviation was −1.5. Native rendering and all computation stayed local.
- Automatic checkpoint recovery was exercised on a copied training run: 65536 →66560 steps, without rerunning behavior cloning. Policy/optimizer and curriculum progress resume; environment maps and episodes reset. Continuation is not bit-exact.

## Attribution and ablations

The same20 development scene IDs per family were used for comparisons with a600-step budget. These comparisons are development evidence, not the final holdout.

| Variant | Open | Blocks | Barrier | Doorway | U-trap |
|---|---:|---:|---:|---:|---:|
| Old PPO + reactive/predictive shield, no map | 0/20 | 20/20 | 3/20 | 0/20 | 0/20 |
| Old PPO + sensor map/planner | 0/20 | 14/20 | 18/20 | 19/20 | 17/20 |
| New trained PPO, no map/planner | 20/20 | 0/20 | 0/20 | 0/20 | 0/20 |
| New trained PPO + sensor map/planner | 20/20 | 20/20 | 20/20 | 20/20 | 20/20 |

The mapping/planning addition is the principal route-finding gain. The new PPO is trained for local tracking, so its planner-off failure is expected. The older policy also benefits substantially from planning. Behavior-cloned, locally PPO-trained and detour-fine-tuned followers all passed 100/100 development routes with the planner; mean U-trap steps fell from 122.05 to 106.10 to 96.25 in that cohort. This is not evidence that the neural network independently learned global route selection.

## Faults, settling and tests

- Closed-loop CPU sensor-fault development pilot: 20/20 goals,0 collisions. It includes a 0.5 s LiDAR outage and 20% random scan/feature dropout across all families. All outage ticks commanded zero; mapping and safety scan inputs were invalidated together. This is a limited pilot, not exhaustive fault qualification.
- Every successful native route received a 1 s zero-command settling check. Maximum displacement:0.186 m; maximum final speed:0.037 m/s; no settling collision. Limits were 0.30 m and 0.20 m/s. This is a short settling check, not long-duration hover validation.
- Automated suite: 30 tests passed, including observed-only occupancy memory, U-trap backtracking, blocked-but-reachable scene witnesses, stale-data stop, progressive training contracts and an actual frozen-policy U-trap regression.
- Original tracked EchoRescue application files remain unchanged. Existing runtime policies, flight gates and prior models are preserved.

## Run and reproduce

From the lab directory:

```bash
# Run the packaged sensor-planned model:
.venv/bin/echorescue-nav-planned --family u_trap --episodes 5 --seed 3200000000
# Equivalent module command:
.venv/bin/python -m echorescue_nav.planned_model --family doorway --episodes 5
# Fresh reproduction of final CPU protocol:
.venv/bin/python scripts/eval_detours.py --model models/planner_ppo_v3/model.zip --episodes 100 --seed 3000000000 --out results/reproduced_v3_cpu.json
# Train from scratch or resume completed checkpoints:
.venv/bin/python scripts/train_waypoint.py
.venv/bin/python scripts/finetune_detours.py
# Native reproduction; use a fresh output directory or explicit --resume:
source /opt/ros/lyrical/setup.bash
export GZ_PARTITION=echorescue_detour_v3_reproduction
.venv/bin/python scripts/physical_detours.py --model models/planner_ppo_v3/model.zip --root runs/detour_v3/reproduction --seed 3100000000 --count 6
# Watch native route finding with the persistent GUI-only cutaway:
export GZ_PARTITION=echorescue_detour_v3_live QT_QPA_PLATFORM=xcb
.venv/bin/python scripts/gazebo_planned_live.py --family u_trap
```

The GUI cutaway plugin must be built with the documented CMake commands in README.md. Simulator/GUI processes require local display/socket permission. TensorBoard remains at http://127.0.0.1:6006/; new training runs and qualification metrics are under detour_v3.

## Evidence and limits

`models/planner_ppo_v3/` contains the selected policy, source checksums, model card and embedded qualification evidence. `runs/detour_v3/` retains training checkpoints, intermediate and baseline evaluations, raw native traces and fault results.

This is one selected training seed on five parameterized static-room families with known 10×10×4 m bounds and localized pose/goal. It does not establish general rescue navigation, unknown building-boundary handling, localization robustness, dynamic-obstacle behavior, acoustic-map planning, hard real-time guarantees, multi-drone coordination or real-flight safety. Unknown-space planning is optimistic and sensor faults are only partially tested. Native physics runs synchronously; reported control latencies are not a hard real-time certification. Broader maps, narrower passages, new topologies, longer hover tests and additional training seeds remain future work.

![Detour qualification](results/planner-v3-qualification.png)

![Actual U-trap trajectory](results/planner-v3-u-trap.png)
