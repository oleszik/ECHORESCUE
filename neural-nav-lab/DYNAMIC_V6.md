# EchoRescue moving-obstacle navigation — V6

**Status: passed the declared bounded moving-obstacle gates.** The frozen system reached 1000/1000 fresh CPU goals and 100/100 native Gazebo goals, with zero collisions. Static regression passed 100/100; 61 automated tests passed. Minimum measured clearance was CPU 0.549 m and native 0.477 m. See [actual results](DYNAMIC_V6_RESULTS.md). Earlier qualified V3–V5 bundles and the original EchoRescue application are preserved.

## Architecture

A single drone uses a sensor-built voxel map and A* route, a trained PPO local waypoint follower, and independent predictive safety. Global routing uses measured occupancy. The safety controller owns motion prediction; inserting noisy predicted object envelopes as hard global walls caused repeated doorway retreats during development.

The map clears occupied cells along observed free rays with a 0.35 m endpoint allowance. Unconfirmed transient hits expire after 0.6 s. Confirmed long contiguous planar structure persists until explicit observed free space clears it. Out-of-order scans cannot erase newer measurements. Mapping consumes each accepted new scan.

A LiDAR-only tracker associates compact vertical clusters and fits translation over up to 1.2 s. Static evidence is stored as bounded contiguous spans, preserving gaps between walls. A separate tracker in the safety controller rolls candidate velocities out for 1.2 s. Safety can brake or escape even for a zero policy command. Its comfort target remains 0.66 m plus a scan-age allowance; desired drone speed is capped at 0.75 m/s. If no candidate satisfies the target, the controller logs a best-effort event and selects the greatest predicted clearance. This is a heuristic, not a safety proof.

V5 random initial headings, bounded localization bias/walk, 4% ray dropout, 0.025 m range noise and delayed registered scans remain active. Invalid or older-than-0.35 s input commands zero velocity. The moving-obstacle phase uses LiDAR and motion/pose measurements; it does not establish realistic acoustic propagation or an acoustic-only moving-obstacle capability.

The planner and safety controller receive no simulator obstacle boxes, object identities, true object poses or scripted trajectories. PPO is a local follower; motion prediction and global route planning are classical algorithms.

## Physical world and visibility

Four randomized families: crossing traffic, head-on approach, a moving doorway obstruction and two crossing bodies. All actor trajectories intersect an unavoided nominal 0.75 m/s start-to-goal flight. Layouts rotate by quarter turns and drone headings vary independently. The room is 10×10×4 m; moving solids are 3.3 m tall, and the doorway is 4.0 m wide. Maximum nominal actor speed is 0.546 m/s; native feedback commands are capped at 0.8 m/s.

Native actors are massive, gravity-disabled solid Gazebo bodies driven continuously by VelocityControl. They are not teleported. Actual body odometry is used only by the world driver and evaluator. Every native trial starts fresh physics. Collision evaluation combines native `/neural/contacts` with relative sweeps against actual actor positions; CPU evaluation also uses relative sweeps, including an actor crossing a stationary drone. An intentional contact probe received a native contact after 13 steps and is excluded from navigation scores.

The GUI plugin continuously hides five room boundaries while retaining the floor, actual obstacles and server-side collisions/sensing. The display shows measured LiDAR, sensor map, yellow planned route, magenta waypoint, cyan actual trail and violet 1.2-second obstacle-motion forecasts. Forecasts and routes are estimates. The Prediction checkbox changes rendering only. See [FLIGHT_VIEW.md](FLIGHT_VIEW.md).

## Training and selection

Three PPO seeds each added 32,768 transitions to V5, ending at 294,912 steps. Four CPU workers cycle scenario families. Optimizer/model checkpoints and curriculum recovery are retained under `runs/dynamic_v6/seed*/`; rerunning `scripts/train_dynamic.py --seed N` resumes safely. A completed-run resume check preserved the training evidence and timestep count.

Under the earlier gap-aware controller, 100 matched development routes per candidate scored seed 2:98, seed 0:97, seed 1:94, preserved V5 weights:93 goals, all without collision. V5 was added before those dynamic holdouts began after a misleading 20-route comparison. Seed 2 was fixed before developing and validating the measured-map route profile.

The measured-map revision uses the same seed-2 policy bytes as the rejected gap-aware candidate. Its change is controller architecture, not extra PPO training. Policy SHA256: `dd1b92f6453d540bd1a3b56c1dbe7db57b06e50c5bc50ddfcf1e40f0806b869d`.

Training evolved during development; bit-exact retraining is not claimed. Frozen model/controller evaluation and commands are reproducible. All work runs locally on the VM; no paid cloud service is used. The VM has 8 vCPU, about 11 GiB RAM and no CUDA GPU. SciPy 1.18.1 was added to the isolated environment, with existing NumPy unchanged.

## Fresh measured-map protocol

Declared before final routes in `runs/dynamic_v6_measured/protocol.json`. No prior final routes are reused.

| Cohort | Seeds per family | Total |
|---|---|---:|
| Development | 3041000000–3041000024 | 100 |
| Static regression, five families | 3000006000–3000006019 | 100 |
| Final CPU, four families | 9000000000–9000000249 | 1000 |
| Final native, four families | 9100000000–9100000024 | 100 |

Development requires ≥95/100 goals, ≥23/25 per family and zero collisions. Static regression requires ≥95/100, ≥18/20 per family and zero collisions. Final CPU requires ≥950/1000, ≥225/250 per family, zero collisions and ≥0.10 m actual moving-body clearance after subtracting the 0.22 m drone radius. Native requires ≥95/100 goals, zero collisions, the same clearance floor, arrival settling ≤0.3 m displacement and ≤0.2 m/s speed after one second. Every native actor must displace ≥0.5 m and stay within 0.15 m of its commanded path.

The model and 22 controller modules freeze before final cohorts. Source snapshots are stored with `models/planner_ppo_v6_measured/`. Input identity and checksums prevent mixing resumed results. TensorBoard at http://127.0.0.1:6006/ watches training and separate CPU/native qualification progress.

## Failed attempts retained

- Transient-only mapping reached 43/50 old static goals. Its incomplete 813/813 dynamic cohort was stopped, not qualified. Evidence/source: `prototype_transient_only/` and `models/development_v6_transient_only/`.
- The first completed frozen candidate passed 1000/1000 CPU routes, but native produced 98/100 goals and two collisions. It failed. A moving body inside a wall gap inherited a static plane label. Evidence/source: `runs/dynamic_v6/failed_native_v1/` and `models/development_v6_failed_native_v1/`.
- The gap-aware candidate passed 98/100 static routes, then completed 966 dynamic CPU routes with 940 goals, 26 doorway timeouts and zero collisions. It was stopped for mathematical futility: even perfect remaining routes could not reach 225/250 doorway goals. No native qualification was run for it. Evidence/source: `runs/dynamic_v6_gap/` and `models/planner_ppo_v6_gap/`.
- Padded envelopes, route hysteresis, policy switching, coverage recovery and a smaller comfort margin were tested on development routes. They did not reliably improve progress and are not used by the selected runtime. Their code/results remain in the lab. The measured-map profile restored the original 0.66 m comfort target and uses one PPO policy.

## Reproduce frozen evaluation

From this lab directory, after the candidate has passed qualification:

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/eval_dynamic.py --profile measured \
  --model models/planner_ppo_v6_measured/model.zip --count 250 --seed 9000000000 \
  --out /tmp/echorescue-v6-cpu-repro.json
GZ_PARTITION=echorescue_v6_native_repro .venv/bin/python scripts/physical_dynamic.py \
  --profile measured --model models/planner_ppo_v6_measured/model.zip \
  --count 25 --seed 9100000000 --root /tmp/echorescue-v6-native-repro --resume
.venv/bin/python -m echorescue_nav.dynamic_model --family doorway
GZ_PARTITION=echorescue_v6_live QT_QPA_PLATFORM=xcb \
  .venv/bin/python scripts/gazebo_dynamic_live.py --family doorway
```

The native command runs four families sequentially, each with fresh physics. The campaign uses isolated partitions and four workers. Gazebo scheduling is not bit-exact; seeds, model, controller and configuration are fixed.

To resume an incomplete measured-map campaign, use `scripts/dynamic_measured_campaign.py`; native pilot evidence must first exist in `runs/dynamic_v6_measured/native_pilot/`. The read-only monitor is `scripts/monitor_dynamic.py --root runs/dynamic_v6_measured`. Counterfactual validation is `scripts/validate_dynamic_cohort.py --root runs/dynamic_v6_measured`. Only after passing, generate the actual report with `scripts/report_dynamic.py --root runs/dynamic_v6_measured --bundle models/planner_ppo_v6_measured`.

## Limits and next work

Qualification covers bounded scripted compact solids, Manhattan static geometry and bounded V5 sensing/localization faults. It does not cover adversarial pursuit, dense crowds, arbitrary meshes, heading-estimation error, unbounded drift, realistic sound propagation, real flight or multiple drones. Zero observed collisions is finite-sample evidence.

Next: single-drone stop/start and occluded moving obstacles, with uncertainty-aware prediction and explicit safe waiting behavior. Keep new development and holdout routes separate before expanding to multiple drones.
