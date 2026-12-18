# EchoRescue Navigation Lab — Simulation Release 1.0

This is the finite single-drone simulation release defined in [RELEASE_TARGET.md](RELEASE_TARGET.md). Actual cold-cohort results, including any failures, are in [SIMULATION_RELEASE_1_RESULTS.md](SIMULATION_RELEASE_1_RESULTS.md). The qualified lab default is selected through `models/qualified_default.json`; the original EchoRescue application's defaults are separate.

V15 fixes unnecessary retreat when a safe requested command or safe waiting is available. It retains the learned PPO weights and the independent safety feasibility checks, speed caps, freshness rules and recovery behavior. It does not claim a new PPO training improvement.

## Run the released controller

From the installed lab (`/home/oles/projects/ECHORESCUE/projects/neural_navigation`) or the authoring `neural-nav-lab` directory:

```bash
export PYTHONPATH="$PWD"
.venv/bin/python -m echorescue_nav.qualified_model
.venv/bin/python -m echorescue_nav.qualified_model --profile v6 --family doorway --seed 23040000000
```

The default smoke is a CPU near-conflict route. To watch the actual native drone, measured LiDAR, reconstructed map and route:

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export QT_QPA_PLATFORM=xcb GZ_PARTITION=echorescue_sim_release1_view
.venv/bin/python scripts/gazebo_qualified_live.py --profile v6 --family doorway
```

The GUI cutaway hides enclosing walls and ceiling while retaining collision geometry. The display shows measured sensor returns and the planned route; it is not the actor's future path. Native live profiles are `near` and `v6`; the V6 live adapter supports `doorway` and `double_crossing`.

## Reproduce checks

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/check_preservation.py
PYTHONPATH=$PWD .venv/bin/python scripts/install_lab_artifacts.py --check-only
```

The original fixed CPU commands and native identities are recorded in `experiments/simulation_release_1/frozen.json` and the bundled `*_identity.json` files. For example, the V6 cold CPU cohort:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/eval_mission.py --profile v6 --seed 24010000000 --out runs/reproduction/cpu_v6.json
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH" GZ_PARTITION=echorescue_release1_reproduction
.venv/bin/python scripts/physical_mission.py --profile v6 --families doorway --seed 24110000000 --count 10 --root runs/reproduction/native_v6_doorway
```

Use a new output path to reproduce executions, or `--resume` with an unchanged native identity to reuse completed results. CPU evaluation resumes its completed rows automatically. TensorBoard:

```bash
.venv/bin/tensorboard --logdir runs --host 127.0.0.1 --port 6006
```

## Scope and stopping point

Once the declared gates and installed-copy checks pass, release 1.0 is finished. Further training is optional and needs a new development objective and separate qualification cohort. Use this frozen release for repeatable single-drone demonstrations or application integration next.

The release does not qualify real aircraft, multiple drones, crowds, arbitrary localization failure, realistic acoustic propagation or navigation during simultaneous total sensor loss. Both stale sensor streams command zero; that alone cannot prevent an approaching actor from hitting a stationary blind drone. No paid services are used. See the target for exact bounded sensor and actor assumptions.

## Archive

`releases/echorescue-navigation-sim-1.0.tar.gz` contains the controller, retained models, frozen evidence, source and reproducible harnesses. Verify with `sha256sum -c echorescue-navigation-sim-1.0.sha256` inside `releases`. The manifest is also embedded as `release-manifest.json`. Dependencies and the VM's ROS/Gazebo installation are not bundled; use `requirements.lock.txt` and the setup notes in the README. Native GUI binaries are specific to the recorded Ubuntu/ROS/Gazebo platform and can be rebuilt from `gui_cutaway`.
