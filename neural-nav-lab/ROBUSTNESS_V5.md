# Heading, localization and delayed-LiDAR qualification — V5

V5 preserves the qualified V4 bundle and adds explicit coordinate-frame handling, bounded localization errors and delayed-scan registration. It remains a single-drone, static-world, planner-assisted PPO navigator. A* chooses global waypoints; PPO tracks them and an independent predictive shield checks velocity commands.

## Observation and control contract

- Starting yaw is uniform on [−π, π]. Native multicopter commands and odometry velocities are body-frame quantities, so both are explicitly transformed using measured attitude. The PPO interface remains world-frame. A measured point cloud is motion-compensated and binned into canonical world-frame policy beams; the agent is not given simulator obstacle geometry.
- Localization has a fixed independent per-axis bias uniform ±0.06 m plus a random walk with standard deviation 0.006 m/√s, clipped at ±0.03 m per axis. Attitude, velocity and goal coordinates remain measured without added estimation error. This is a bounded position-error study, not unbounded SLAM drift.
- LiDAR has additional 0.025 m Gaussian range noise, 4% independently missing rays and 0–2 buffered-scan delay with one-scan jitter (nominally 0–0.2 s at 10 Hz). The protocol lists delay in nominal seconds; the implementation delays received scans by count, so irregular native publication intervals can change actual elapsed delay. Total ages are measured in each trial. The accepted total native scan age is at most 0.35 s; older or invalid data commands braking independently in both the agent and safety shield.
- Mapping uses the estimated measurement-time pose of each delayed scan. Native poses are interpolated from odometry history. If odometry finishes one sample before the scan, position is extrapolated using measured world velocity for at most 25 ms; scans with larger unbracketed gaps are rejected. Attitude is interpolated or held at the nearest endpoint in that small interval. No ground-truth obstacle map or witness route enters control.
- Safety reprojects the delayed measured hit cloud relative to the current estimated vehicle position and predicts clearance at 0.65 m. It receives neither the planner's map nor the goal. Native final approach also uses the estimated position. Actual simulator position is used for evaluation, physics, collision checks and success labels only.

## Training and frozen tests

Three fine-tuning seeds start from the preserved V4 policy, each adding 65,536 transitions. Four workers cycle the five layout families. Curriculum: heading first, then position bias/walk, then delayed scans. Complete policy/optimizer checkpoints and curriculum counters resume automatically; environment RNG/map states reset, so recovery is not bit-exact.

The predeclared protocol is `runs/robustness_v5/protocol.json`. Selection uses 100 CPU development routes per candidate, with IDs 2400000000–2400000019. Native development uses separate 2500000000-series IDs. Final CPU IDs are 4000000000–4000000199, 200 per family (1,000 total). Final native IDs are 4100000000–4100000019, 20 per family (100 total). No final scene IDs overlap prior V4 demonstrations or qualification.

Acceptance: ≥950/1000 CPU goals, ≥180/200 in each family, zero observed collisions; ≥95/100 native goals, zero observed collisions, and one-second arrival settling with ≤0.3 m displacement and ≤0.2 m/s final speed. Policy and controller hashes are frozen before either final cohort. All native trials start fresh physics servers with actual multicopter dynamics, LiDAR and IMU. There is no analytic native LiDAR fallback.

## Commands

Run from the lab directory. All computation is local; no paid services are used.

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
GZ_PARTITION=echorescue_v5_frame_probe .venv/bin/python scripts/probe_robust_frames.py
.venv/bin/python scripts/train_robustness.py --seed 0
.venv/bin/python scripts/train_robustness.py --seed 1
.venv/bin/python scripts/train_robustness.py --seed 2
.venv/bin/python scripts/robustness_campaign.py
```

Before the campaign, reproduce its native development prerequisite using:

```bash
GZ_PARTITION=echorescue_v5_native_dev .venv/bin/python scripts/physical_robustness.py \
  --model models/planner_ppo_v4/model.zip --root runs/robustness_v5/native_baseline_dev \
  --seed 2500000000 --count 1 --resume
```

The development ablation uses 50 routes per fault stage and policy. Both V4 and fine-tuned V5 weights run through the new V5 sensor/control adapter; this isolates policy-weight changes and does not claim that the unmodified V4 application handled these faults. Stages are noise only, heading, heading plus position error, and all effects including delay.

TensorBoard remains at http://127.0.0.1:6006/, under `robustness_v5/`. Per-trial results, model identity, pose/age metrics and native traces are saved incrementally; reruns skip completed trials after verifying identity. Five isolated Gazebo partitions can run concurrently within local VM resources.

## Measured development evidence

The four native coordinate probes passed at yaw 0°, +90°, −90° and 180°. Identical world-X commands moved 0.677–0.679 m in X and only about 0.0018 m sideways. The first 15 combined-fault CPU routes and five native development routes all reached their goals without collision. These are development checks, not the final qualification. Final evidence is recorded in `runs/robustness_v5/` when complete.

Starting heading is randomized at spawn and held by the multicopter controller; rapid yaw manoeuvres and rotating-scan motion distortion are not qualified.

Remaining scope: moving obstacles, heading-estimation errors, unbounded drift, real acoustic propagation, real flight and multiple drones are unqualified. Zero observed collisions in a bounded simulator cohort is not a safety guarantee.

The body-frame conventions were checked against the official [Lee velocity controller](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/multicopter_control/LeeVelocityController.cc) and [odometry publisher](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/odometry_publisher/OdometryPublisher.cc), then verified in the installed simulator by the four-heading probe.

## Completed training and CPU holdout

Seeds 0, 1 and 2 each added 65,536 transitions, ending at 262,144 cumulative transitions. Fine-tuning took 515.8 s, 512.9 s and 508.1 s respectively with the three runs concurrent on local CPU. Development scores were 98/100, 100/100 and 100/100; seed 2 was selected at 87.68 mean steps. Its frozen CPU holdout completed 1,000/1,000 goals with zero collisions. Native qualification is recorded independently by the campaign and must finish before loading the V5 runtime.

The completed 400-route development ablation found 50/50 goals without collisions for both weight sets at every stage. This does not establish a success-rate benefit from fine-tuning; the new frame and time-registration adapter is the main added capability.

## Completed native holdout

The selected frozen policy passed all 100 fresh native flights with zero observed collisions and all one-second settling checks passed. Native starting headings covered approximately −176.7° to +179.1°. Maximum measured pose error was 0.119 m on CPU and 0.112 m natively. Native total scan age reached 0.600 s; 178 control cycles had stale data above the 0.35 s acceptance threshold and were rejected for braking/recovery. This is not a claim that navigation continued accepting 0.600 s old scans. See `ROBUSTNESS_V5_RESULTS.md` and the raw traces.

After qualification:

```bash
.venv/bin/python scripts/report_robustness.py
.venv/bin/python -m echorescue_nav.robust_model --family nested_deadend
export DISPLAY=:0 QT_QPA_PLATFORM=xcb
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
GZ_PARTITION=echorescue_v5_view .venv/bin/python scripts/gazebo_robust_live.py --family connected_rooms
```

The viewer shows time-compensated sensor returns and the sensor-built map in estimated world coordinates; its cyan trail is the actual simulator trajectory. A regression test verifies that enabling telemetry does not change commands or map updates.
