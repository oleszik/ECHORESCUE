> Current finite release: [Simulation Release 1.0](SIMULATION_RELEASE_1.md), with [actual benchmark results](SIMULATION_RELEASE_1_RESULTS.md). Historical milestones below remain for reproducibility.

# EchoRescue Neural Navigation Lab

**V14 expanded qualification failed — not promoted.** The frozen stack reached **60/60 new native Gazebo goals with zero collisions**, but earlier-family CPU regressions reached **456/470**: 10 doorway and 4 two-actor crossing timeouts, all in the V6 profile (86/100, below the required 95%). All 106 tests and 530 command audits passed. V10 remains the qualified lab default; original application defaults are unchanged. See [expanded results and retained failures](V14_EXPANDED_RESULTS.md) and [fixed protocol](V14_EXPANDED_PROTOCOL.md). Run the guarded default with `PYTHONPATH=$PWD .venv/bin/python -m echorescue_nav.qualified_model`; initial-only or failed qualification cannot select a new default.

**Latest opt-in recovery experiment: V14 passed its initial gate** — [actual results](EVASIVE_V14_RESULTS.md): **90/90 CPU goals, 15/15 native Gazebo goals, zero collisions/timeouts**, 103 tests and 105 independent command audits passed. Fresh-sensor emergency evasion continues while normal navigation reacquires; the normal follower still uses three fresh scans and a speed ramp. PPO weights are unchanged. Run `PYTHONPATH=$PWD .venv/bin/python -m echorescue_nav.evasive_model`; view `scripts/gazebo_evasive_live.py`. V10 remains the default for its original qualified scope, pending larger native qualification and earlier-family regression for V14. [Protocol](EVASIVE_V14.md).

**Retained rejected revisions:** V12 passed CPU but collided in 2/15 native flights; V13 collided in 1/15. Their frozen sources, final cohorts and reports remain preserved: [V12](RETURN_V12_RESULTS.md), [V13](ESCAPE_V13_RESULTS.md). V14 uses entirely new final seeds.

**V11 near-conflict experiment (not promoted):** [actual comparison](CONFLICT_V11_RESULTS.md). Acoustic backup reached 90/90 CPU goals and 14/15 native Gazebo goals, with one native collision after LiDAR recovery. Matched stop/reacquire reached 30/90 CPU and 5/15 native goals, with 60 and 10 collisions respectively. All 87 tests and 210 command-contract audits passed. The frozen V11 candidate failed its zero-collision gate; V10 remains the qualified default within its original bounded scope. [Protocol and commands](CONFLICT_V11.md).

**Current outage-recovery stack:** [V10 actual results](OUTAGE_V10_RESULTS.md): **600/600 CPU routes, 60/60 native Gazebo flights, zero collisions**, 470/470 earlier-family CPU regressions and 80 tests passed. The independent guard stops on stale LiDAR, confirms three distinct fresh scans and ramps speed after recovery. All 660 cold traces passed an independent command audit. Three PPO fine-tunes did not improve development results; V9 weights remain selected. Run `.venv/bin/python -m echorescue_nav.outage_model`; watch `scripts/gazebo_outage_live.py`. See [bounded protocol and reproducible commands](OUTAGE_V10.md). IMU/localization remain available; arbitrary imminent-contact outages and acoustic backup remain unqualified. Earlier stacks remain preserved.

**Preserved V9 continuous-flight stack:** [V9](CONTINUOUS_V9_RESULTS.md) passed **600/600 CPU routes and 60/60 native Gazebo flights**, with zero collisions. All 74 tests and 380/380 earlier-family CPU regressions passed. V9 uses denser LiDAR and retains V8 PPO weights; three fine-tunes did not improve development results. No programmed survey hold is used; each occluded case requires drone movement during a visibility gap. Run `.venv/bin/python -m echorescue_nav.continuous_model`; watch `scripts/gazebo_continuous_live.py`. See [scope and commands](CONTINUOUS_V9.md). V8 and earlier stacks remain preserved.

**Preserved V8 reveal and re-occlusion model:** [PPO V8](REVEAL_V8_RESULTS.md) passed **900/900 CPU routes and 90/90 native Gazebo flights**, with zero collisions. All 69 tests passed. Short/long scenarios include fixed 6/10 s survey holds; continuous-flight long occlusion remains unqualified. Run `.venv/bin/python -m echorescue_nav.reveal_model`; watch `scripts/gazebo_reveal_live.py`. See [scope and commands](REVEAL_V8.md). V7 and earlier models remain preserved.

**Preserved V7 stop/start and occlusion model:** [PPO V7](STRESS_V7_RESULTS.md) passed **900/900 CPU routes and 90/90 native Gazebo flights**, with zero collisions, on the bounded [V7 protocol](STRESS_V7.md). Three seeds were trained; all 65 tests passed. Run `.venv/bin/python -m echorescue_nav.stress_model`; watch `scripts/gazebo_stress_live.py`. V6 and all earlier models remain available.

**Preserved V6 moving-obstacle model:** [PPO V6 with measured-map routing and predictive safety](DYNAMIC_V6_RESULTS.md) passed **1,000/1,000 CPU routes and 100/100 native Gazebo flights**, with zero observed collisions, under the bounded scenarios in [the protocol](DYNAMIC_V6.md). Static regression: 100/100; automated tests: 61. Run `.venv/bin/python -m echorescue_nav.dynamic_model --family doorway`; watch using `scripts/gazebo_dynamic_live.py --family doorway`. Original application defaults and earlier models remain preserved.

**Preserved V5 robustness model:** [planner-assisted PPO V5](ROBUSTNESS_V5_RESULTS.md) passed 1,000/1,000 CPU routes and 100/100 native Gazebo flights under random headings, bounded position error and delayed LiDAR, with zero observed collisions. Run `.venv/bin/python -m echorescue_nav.robust_model --family nested_deadend`. See [protocol and commands](ROBUSTNESS_V5.md). Earlier stacks remain preserved.

**Preserved V4 generalization model:** [planner-assisted PPO v4](GENERALIZATION_V4_RESULTS.md) passed 1,000/1,000 untouched CPU routes and 100/100 fresh native Gazebo flights with zero observed collisions. Run `.venv/bin/python -m echorescue_nav.generalization_model --family nested_deadend`. See [protocol and commands](GENERALIZATION_V4.md).

**Preserved V3 stack:** [planner-assisted PPO v3](PLANNER_V3_RESULTS.md) remains runnable with `.venv/bin/echorescue-nav-planned --family u_trap`. Earlier selected models remain available.

**Previous sparse-scene model:** see [qualification and commands](SELECTED_MODEL.md). The selected CPU stack passed a fresh 600-scene gate with zero observed collisions; the original pilot results below are retained for comparison.

Isolated, local-compute, single-drone research lab implemented and executed on 2026-11-24. Existing EchoRescue runtime defaults, mission policies, flight gates, models and source files are unchanged. This package is opt-in and does not connect to an aircraft, MAVLink endpoint or the existing ArduPilot stack.

## Files in this checkout

The checkout includes source, test code, small fixtures, model cards, and selected research reports. Historical model checkpoints and full campaign archives are stored separately. Running the historical model commands requires the checkpoints referenced by their model cards.

The runnable test subset uses the Python dependencies, the local clustering accelerator, and the mission-view plugin built against the Gazebo development libraries.

```bash
./scripts/setup.sh
.venv/bin/python scripts/build_ordered_components.py
source /opt/ros/lyrical/setup.bash
cmake -S gui_mission_view -B gui_mission_view/build
cmake --build gui_mission_view/build -j2
.venv/bin/python -m pytest -q @tests/public-pytest.args
```

The public test selection omits the 200 cases that depend on the archived inputs below. Restore these paths before running `.venv/bin/python -m pytest -q`.

- `experiments/room_background_replay_fixture_1/observations.json`
- `experiments/room_interval_replay_1/observations.json`
- `experiments/room_recovery_holdout_1/cpu-0/mission-results.json`
- `experiments/room_timed_development_1/first_failure_snapshot.json`
- `models/planner_ppo_v3/model.zip`
- `models/selected_cpu_ppo/model.zip`

## Machine and compatibility

- Ubuntu 26.04.1, Linux 7.0.0-38, Python 3.14.4.
- VMware VM: 8 virtual CPUs on an Intel i5-12490F host, 11 GiB RAM, 4 GiB swap; initially 75 GiB free disk.
- VMware SVGA II graphics, no exposed NVIDIA GPU or CUDA. PyTorch `2.15.0+cpu` runs on CPU with two Torch threads.
- Existing ROS 2 Lyrical and Gazebo Jetty / gz-sim 10.5.0 vendor packages are used after sourcing `/opt/ros/lyrical/setup.bash`. No system ROS packages were replaced. The initial sudo installation attempt required authentication; inspection then confirmed the necessary simulation packages were already installed.
- [Gazebo's supported ROS pairing](https://gazebosim.org/docs/jetty/ros_installation/) and [multicopter controller reference](https://github.com/gazebosim/gz-sim/blob/gz-sim10/examples/worlds/multicopter_velocity_control.sdf).

The original application is `/home/oles/projects/ECHORESCUE`, which already had substantial uncommitted changes. The installed repository package is `projects/neural_navigation`. Its `.venv` links to the isolated local environment in `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab/.venv`; editable installation imports the repository source. The working authoring/evidence copy is `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`. A fresh checkout can create its own environment with `scripts/setup.sh`. Fingerprints and preexisting Git status are retained in `results/inventory`; `results/preservation.json` records verification of the original files.

## Implemented architecture

`NavigationEnv` is a Gymnasium environment with a velocity-servo point-mass model, spherical collision envelope (radius 0.22 m), 0.1 s policy timestep, bounded acceleration, wind disturbances and a 240-step timeout. It is the fast PPO training backend. It is not a rotor-dynamics model.

`GazeboNavigationEnv` is an opt-in Gymnasium backend connected to a paused physical Gazebo scene. The generated quadrotor has four motor models and the built-in `MulticopterVelocityControl`, DART physics, native 3D GPU LiDAR, IMU, contact sensing and odometry. All assets are generated locally: no Fuel downloads or external simulator services are required. World generation and dynamics use the same box geometry as the fast environment. Gazebo acoustic readings are calculated independently from the scene geometry at the actual simulated drone position.

### Observations and sensing

The 129-element observation contains:

| Indices | Values |
|---|---|
| 0–2 | Relative goal position / 10 m |
| 3–5 | Velocity / 2 m/s |
| 6–8 | Gravity-compensated specific force / 12 m/s² |
| 9–56 | 48 LiDAR ranges / 10 m |
| 57–80 | 24 acoustic cone first-return ranges / 6 m |
| 81–104 | Acoustic round-trip times / (12 / 343) s |
| 105–128 | Relative acoustic return amplitudes |

LiDAR uses 16 azimuths × 3 elevation bands in the CPU backend. Gazebo generates 48 × 5 = 240 beams and samples nearest beams for the policy. CPU LiDAR includes 1.5 cm Gaussian noise and level-dependent dropout. Gazebo uses its native sensor output; it refuses to substitute analytic LiDAR or IMU when native sensors are unavailable.

Acoustics use 8 azimuths × 3 elevations with five rays per cone, 343 m/s sound speed, 50 µs time quantization, range noise, attenuation, reflectivity and dropout. This is an approximate first-return model: no wave solver, material transmission, diffraction, phase, reverberation or multipath reconstruction. The ROS acoustic node publishes 72 physical-unit values (range, time, amplitude) on `/neural/acoustic` without reading LiDAR.

All three sensor configurations retain relative-goal localization, velocity and IMU. “Acoustic-only” and “LiDAR-only” refer to obstacle sensors; they do not imply navigation without localization. Inactive sensor blocks are zeroed. Safety uses only the active obstacle modality. Combined sensing currently uses LiDAR for the shield and both modalities for PPO.

### Randomization, progression and safety

Each CPU reset randomizes spawn height/lateral position, goal, obstacle boxes, reflectivity and wind. Four difficulty levels contain 0, 4, 8 and 14 obstacles. Each worker advances one level every 2,500 transitions; with four workers this means aggregate thresholds of 10k, 20k and 30k transitions. Explicit difficulty overrides support paired evaluations. Spawns and goals have obstacle clearance, but global reachability is not certified.

Swept segment/AABB collision detection expands obstacles by the drone radius, preventing tunneling. Collision/success terminate an episode; timeouts truncate it. SB3 vector environments automatically reset. The independent `SafetyController` removes commands toward nearby surfaces using a braking-distance margin and stops commands for stale/invalid data. Sparse rays and finite cones do not provide a collision-free guarantee.

For ROS integration, `ros_safety.sh` runs a **separate process** at 20 Hz. It consumes `/neural/raw_cmd_vel`, 3D point clouds and odometry, and emits `/neural/cmd_vel`. Command, sensor or odometry age over 250 ms causes a stop command. The direct Gazebo Gym backend uses the shield library inside its process; the separate ROS watchdog is for the ROS command path. Do not run both command sources at once.

The physical backend repositions the same generated scene on reset and warms the motor controller. It does not randomize the world on each reset or guarantee an exact restoration of every physics state. Generate/relaunch different scene seeds for physical scene randomization. CPU reset randomization is fully automatic.

### PPO, checkpoints and monitoring

CPU PPO uses four environments, 256 steps/worker per rollout, 128-sample minibatches, five update epochs, `[64,64]` MLP, learning rate 3e-4 and gamma 0.99. Policies and optimizer state are checkpointed at update boundaries every 8,192 aggregate transitions and on clean completion. Atomic checkpoint files are paired with metadata. Recovery searches newest to oldest, skips incomplete/corrupt pairs, rejects incompatible run configurations and restores curriculum progress. `--steps` means target total transitions; rollouts can round the target up.

Resume restores policy/optimizer and curriculum, then starts fresh episodes. It is not a bit-exact continuation of environment state, partial rollouts or random streams. An abrupt failure can lose transitions since the last completed checkpoint.

TensorBoard records PPO losses, rewards, episode length, success, collisions, interventions and difficulty. CSV episode logs, static 3D trajectories and training/comparison charts provide additional inspection.

## Reproduce

Run these from this lab directory. Dependencies are isolated from the existing application's Python environment.

```bash
./scripts/setup.sh
.venv/bin/python -m pytest -q
.venv/bin/python -m pip check

# Equal-budget three-sensor experiment, paired held-out seeds 10000–10029.
.venv/bin/python scripts/benchmark.py --steps 32768 --episodes 30
# Same commands resume automatically; this extends each run to 65,536 steps.
.venv/bin/python scripts/benchmark.py --steps 65536 --episodes 30

# Larger experiments can use multiple independent training seeds.
.venv/bin/python scripts/benchmark.py --steps 262144 --episodes 100 --seeds 0 1 2 --root runs/extended

.venv/bin/tensorboard --logdir runs --host 127.0.0.1 --port 6006
.venv/bin/python scripts/plot_results.py
.venv/bin/python -m echorescue_nav.cli visualize --run runs/combined_seed0 --out results/combined-trajectory.png
```

`requirements.lock.txt` pins the tested Python package versions; setup installs CPU-only Torch before resolving the lock. System prerequisites for another Ubuntu 26.04 machine are `python3-venv`, `python3-numpy`, ROS Lyrical and `ros-lyrical-ros-gz`. ROS helper processes intentionally use system Python to access the installed ROS Python dependencies; PPO uses the lab venv.

Gazebo runs in its own transport partition `echorescue_neural_lab`; ROS uses domain 73. It must have local socket permission. In restricted Codex execution, simulator, bridge, ROS nodes and TensorBoard require expanded execution permission for local sockets. On a normal VM terminal these commands need no sudo.

```bash
.venv/bin/python -m echorescue_nav.cli world --seed 10000 --difficulty 1 --out results/world.sdf
# Terminal 1: paused physical server, no GUI required.
./scripts/gazebo.sh -s --headless-rendering -v 3 results/world.sdf
# Optional GUI: ./scripts/gazebo.sh -g

# Terminal 2: direct Gym smoke test; do not run a ROS command publisher concurrently.
source /opt/ros/lyrical/setup.bash
export GZ_PARTITION=echorescue_neural_lab
.venv/bin/python scripts/gazebo_smoke.py
.venv/bin/python -m echorescue_nav.cli train --backend gazebo --run runs/gazebo_smoke --steps 512

# Separate ROS integration path, after stopping direct Gym command sources.
./scripts/ros_bridge.sh
# In other terminals:
./scripts/ros_safety.sh
./scripts/ros_acoustic.sh --scene results/world.json
source /opt/ros/lyrical/setup.bash
export GZ_PARTITION=echorescue_neural_lab ROS_DOMAIN_ID=73
python3 scripts/ros_integration.py
```

The ROS integration test advances a paused world itself. For interactive ROS control use `-r` with the server instead and send `geometry_msgs/msg/Twist` to `/neural/raw_cmd_vel`. Keep the safety process running. The Gym backend assumes a paused world and exclusive stepping/control ownership.

## Evidence and limits

See `RESULTS.md` for measured results and remaining blockers. `results/` includes test output, original application regression results, Gazebo and ROS integration evidence, plots and machine inventory. `runs/` contains actual trained policies, paired evaluations, CSV episodes and TensorBoard events.

This is a research baseline, not a qualified rescue navigation controller. No multi-drone training, sim-to-real claim, PX4/ArduPilot integration, real-aircraft operation or paid cloud service is included. The existing EchoRescue safety gates remain unchanged.

## Watch the live Gazebo demo

Open a native Gazebo window with a repeating, near-real-time flight of the selected model past two blocks directly obstructing the start-to-goal line. The orange drone detours around red blocks toward the green goal marker; cyan dashes show the blocked direct route. The walls and ceiling are hidden continuously in the GUI only, including after physics restarts. Close Gazebo to stop the demo.

```bash
source /opt/ros/lyrical/setup.bash
cmake -S gui_cutaway -B gui_cutaway/build
cmake --build gui_cutaway/build -j2
export GZ_PARTITION=echorescue_neural_live QT_QPA_PLATFORM=xcb
.venv/bin/python scripts/gazebo_live.py
```

The demo owns simulation stepping. Its separate transport partition leaves other EchoRescue simulations alone. Logs and current flight status are in `results/obstructed_demo/` and `results/obstructed-demo.log`. Each replay restarts the physics server to avoid stale controller state.

The persistent cutaway now uses the GUI-only `EchoRescueCutaway` plugin, replacing the one-time wireframe toggles. Build instructions, the blocked-route baseline and the next milestone are in [NEXT_STEPS.md](NEXT_STEPS.md).

## Live perception and planning display

The v3 Gazebo demo includes native LiDAR views, the sensor-built map, the current planned route, the active waypoint and the actual flight trail. See [FLIGHT_VIEW.md](FLIGHT_VIEW.md) for the colour legend and controls.

## Unconfirmed motion safety experiment

The separate `room_uncertain` candidate tests emergency escape before motion confirmation, retained uncertain hazards and denser LiDAR. It does not replace the validated application profile or change PPO weights. Frozen protocol, actual results, failed development runs and reproducible commands are in [ROOM_UNCERTAIN_RESULTS.md](ROOM_UNCERTAIN_RESULTS.md).

## Scan-history motion tracking

The separate `room_surface` candidate tests measured prior-free-space evidence to reject motion caused by changing views of static clutter. Its unchanged full-mission gates, paired perception controls and forced native approach exposures are reported in [ROOM_SURFACE_RESULTS.md](ROOM_SURFACE_RESULTS.md). It does not change the selected application model.

## Coherent motion forecasts

The separate `room_coherent` candidate gives planning and independent safety the same measured forecast calculations, adds advance reserve for detection loss and distinguishes temporary traffic from static route failure. Frozen full-mission results, failed prototypes, retained sensor controls and native exposures are in [ROOM_COHERENT_RESULTS.md](ROOM_COHERENT_RESULTS.md). The selected validated application profile is preserved.
