<div align="center">

# ECHORESCUE

### Autonomous aerial robotics for search and rescue

A simulation research platform exploring how drones can navigate unfamiliar indoor environments, collect evidence of potential survivors and return safely.

[![Build & tests](https://github.com/oleszik/ECHORESCUE/actions/workflows/tests.yml/badge.svg)](https://github.com/oleszik/ECHORESCUE/actions/workflows/tests.yml)
[![Research snapshot](https://img.shields.io/badge/research-1.0.0-0891b2)](docs/research-release-notes.md)
[![Simulation only](https://img.shields.io/badge/status-simulation%20only-64748b)](#scope-and-limitations)
[![License](https://img.shields.io/badge/license-proprietary-64748b)](LICENSE)

**[Open the interactive mission replay](https://oleszik.github.io/ECHORESCUE/)** · [Gazebo demonstration](#gazebo-in-action) · [Research results](#research-results) · [Quick start](#quick-start)

**Simulation Release 1.0 · Frozen navigation qualification**

| CPU navigation goals | Native Gazebo goals | Observed collisions |
| :---: | :---: | :---: |
| **560 / 560** | **80 / 80** | **0** |

<sub>Frozen single-drone qualification cohorts · [Experimental protocol](neural-nav-lab/RELEASE_TARGET.md) · [Full evaluation](neural-nav-lab/SIMULATION_RELEASE_1_RESULTS.md)</sub>

<br>

<img src="neural-nav-lab/results/live-full-mission-view/doorway/live.png" alt="Live native Gazebo mission showing the simulated room, measured sensor returns and planned route" width="100%">

<sub>Actual native Gazebo search-and-return demonstration: measured sensor returns, planned route and mission state. This is a separate demonstration, not an additional qualification trial.</sub>

</div>

## What is ECHORESCUE?

Search-and-rescue robots need to navigate uncertain indoor environments while collecting useful evidence and managing their own safety. ECHORESCUE is an engineering research platform for investigating that problem in simulation.

It combines classical planning, learned navigation, sensor processing, mission coordination and independent evaluation. The project includes both a lightweight deterministic simulator and two distinct integrated 3D research environments.

| **Perceive** | **Plan & navigate** | **Complete a mission** |
| --- | --- | --- |
| Simulated LiDAR, occupancy mapping and camera evidence | A* planning, PPO local navigation and independent safety checks | Exploration, assigned-zone search, return and mission reporting |

## Gazebo in action

### Native search and return

The Navigation Lab runs single-drone missions in Gazebo Jetty with a measured-map planner, learned local follower and independent command safety logic. The custom mission viewer displays the drone's planned route, measured sensor returns and actual trail.

<p align="center">
  <img src="neural-nav-lab/results/live-full-mission-view/outage/completed.png" alt="Completed native Gazebo search-and-return mission with the flown trail, confirmed beacon and home goal" width="94%">
</p>

*Recorded crossing/outage demonstration: the simulated distress beacon was confirmed, the vehicle returned home and settled, and the command audit passed. [Demonstration report](neural-nav-lab/LIVE_FULL_MISSION_VIEW_RESULTS.md).*

### Mission visualization

The local neural-navigation dashboard provides a read-only view of measured telemetry, the reconstructed route, search outcome and final mission state.

<p align="center">
  <img src="neural-nav-lab/results/search-return-application-view.png" alt="EchoRescue neural-navigation dashboard showing a completed native simulation with measured trajectory and telemetry" width="94%">
</p>

[Local dashboard guide](neural-nav-lab/application-integration/overlay/docs/dashboard-simulation-controls.md) · [Public replay of the separate deterministic multi-agent simulator](https://oleszik.github.io/ECHORESCUE/)

### ArduPilot SITL flight integration

The original 3D flight stack connects ROS 2 Jazzy, ArduPilot SITL and Gazebo Harmonic. Its accepted v0.15.0 flight followed nine planner-generated targets, crossed a doorway in both directions, returned and landed. Later core milestones added LiDAR frontier exploration and controlled rendered-camera evidence.

<p align="center">
  <img src="docs/assets/v0.15.0-gazebo-doorway.png" alt="ArduPilot Iris quadrotor crossing a doorway in the original Gazebo Harmonic simulation" width="80%">
</p>

[Reproduce the original Gazebo flight](docs/portfolio-gazebo-demo.md) · [Flight acceptance report](artifacts/v0.15.0-planner-flight-graphical.json)

## Research results

### Navigation Lab · Simulation Release 1.0

A frozen single-vehicle evaluation covered six CPU profiles and five native Gazebo scenario groups. The protocol and acceptance gates were defined before the final evaluation.

| Evaluation | Result |
| --- | ---: |
| CPU navigation goals | **560 / 560** |
| Native Gazebo navigation goals | **80 / 80** |
| Observed collisions and timeouts in these cohorts | **0** |
| Independent command audits | **640 / 640** |
| Automated release tests | **112 passed** |

<p align="center">
  <img src="neural-nav-lab/results/simulation-release-1-summary.png" alt="Actual CPU and native Gazebo qualification results by scenario group" width="100%">
</p>

[Qualification results](neural-nav-lab/SIMULATION_RELEASE_1_RESULTS.md) · [Release protocol](neural-nav-lab/RELEASE_TARGET.md) · [Released controller and setup](neural-nav-lab/SIMULATION_RELEASE_1.md)

### Assigned-zone search and return

A separate mission evaluation recorded **24/24 CPU missions and 8/8 native Gazebo missions** completed, with correct synthetic-beacon search outcomes, successful return and settling, and zero observed collisions in those cohorts. Positive and negative cases are paired; these are not 32 independent scene configurations.

[Search-and-return evaluation](neural-nav-lab/SEARCH_RETURN_RESULTS.md)

### Ongoing reliability research

| Study | Finding |
| --- | --- |
| [Temporal sensor warnings](neural-nav-lab/ROOM_TEMPORAL_CAUTION_RESULTS.md) | Filtering reduced static-noise warnings but also missed genuine body-contributed warnings. Experimental results were retained; the filter was not promoted into mission control. |
| [OpenMP worker budget](reliability-research/thread-budget-v1/README.md) | A library probe demonstrated an explicit eight-worker team capped at one. Improvement to flight reliability has not been established; the follow-up comparison was stopped pending baseline completion. |

[Research manuscript: Evidence-gated navigation for simulated indoor aerial search and rescue](docs/navigation-research-paper.md) · [Research snapshot release notes](docs/research-release-notes.md)

## System architecture

ECHORESCUE has three distinct research components. Results from one component are not automatically transferable to another.

| Component | Purpose | Technology |
| --- | --- | --- |
| **Mission simulator** | Deterministic multi-agent exploration, shared mapping, energy management and mission replay | Python, browser dashboard |
| **Core 3D flight stack** | Closed-loop single-vehicle flight, mapping and controlled camera evidence | ROS 2 Jazzy, ArduPilot SITL, Gazebo Harmonic, MAVLink |
| **Navigation Lab** | Opt-in hybrid classical/neural navigation, bounded outage recovery and assigned-zone missions | ROS 2 Lyrical, Gazebo Jetty, Gymnasium, PyTorch/PPO, C++ |

The Navigation Lab is separate from the core ArduPilot stack; it does not change the original application's flight defaults.

```mermaid
flowchart LR
    S["Simulated sensors & pose"] --> M["Perception / mapping"]
    M --> P["Navigation & mission planning"]
    P --> C["Command safety & control"]
    C --> G["Simulated vehicle"]
    G --> S
    G -. "Evaluation only" .-> E["Independent evaluation"]
    E --> R["Reports & mission visualization"]
```

*Conceptual overview of the research workflow. The implementations differ by simulator; ground truth is reserved for evaluation rather than exposed as a shortcut to the controller.*

[Architecture decisions](docs/adr/README.md) · [Navigation Lab documentation](neural-nav-lab/README.md)

## Engineering evidence

The original 3D stack has committed machine-readable acceptance reports covering nominal operation, sensor faults and recovery cases.

| Milestone | Evidence |
| --- | --- |
| Closed-loop flight and waypoints | [v0.14.3](artifacts/v0.14.3-flight-smoke-owned.json) · [v0.14.4](artifacts/v0.14.4-waypoint-smoke-owned.json) |
| Indoor world and collision evaluation | [v0.14.5](artifacts/v0.14.5-indoor-graphical-owned.json) · [negative collision test](artifacts/v0.14.5-indoor-negative-collision.json) |
| Known-map indoor navigation | [v0.15.0](artifacts/v0.15.0-planner-flight-graphical.json) |
| Sensor discovery and replanning | [v0.15.1](artifacts/v0.15.1-sensor-replanning-graphical.json) · [v0.15.2](artifacts/v0.15.2-multi-obstacle-graphical.json) |
| Autonomous frontier exploration | [v0.16.0](artifacts/v0.16.0-frontier-graphical.json) · [sensor dropout](artifacts/v0.16.0-frontier-sensor-dropout.json) |
| Controlled camera-based survivor evidence | [v0.16.1](artifacts/v0.16.1-visual-graphical-revalidated.json) · [distractor](artifacts/v0.16.1-visual-distractor-acceptance-revalidated.json) · [camera dropout](artifacts/v0.16.1-visual-camera-dropout-final-revalidated.json) |

<details>
<summary>Core development history and additional acceptance cases</summary>

| Milestone | Documentation |
| --- | --- |
| v0.1–v0.12 | [Deterministic simulator, multi-agent experiments and uncertain perception](docs/) |
| v0.13 | [ROS 2 bridge](docs/v0.13-ros2-bridge.md) |
| v0.14.0–v0.14.2 | [3D baseline](docs/v0.14-3d-integration-baseline.md) · [MAVLink telemetry](docs/v0.14.1-mavlink-telemetry-bridge.md) · [Coordinate frames](docs/v0.14.2-coordinate-frames.md) |
| v0.14.3–v0.14.5 | [Flight](docs/v0.14.3-flight-milestone.md) · [Waypoints](docs/v0.14.4-waypoint-navigation.md) · [Indoor world](docs/v0.14.5-indoor-reference-world.md) |
| v0.15.0–v0.15.2 | [Planning bridge](docs/v0.15.0-planner-flight-bridge.md) · [Sensor replanning](docs/v0.15.1-sensor-replanning.md) · [Multiple obstacle revisions](docs/v0.15.2-multi-obstacle-replanning.md) |
| v0.16.0–v0.16.1 | [Frontier exploration](docs/v0.16.0-autonomous-frontier-exploration.md) · [Visual evidence and limits](docs/v0.16.1-visual-survivor-detection.md) |

See [artifacts](artifacts/) for the complete collection, including fault, recovery and headless-run reports.

</details>

## Quick start

### 1. Explore without installation

Open the [browser mission replay](https://oleszik.github.io/ECHORESCUE/) to inspect recorded multi-agent grid missions.

### 2. Run the lightweight core

The core requires Python 3.10+ and has no third-party runtime dependencies. For an authorized local checkout:

```bash
python -m pip install -e .
python -m echorescue --drones 4 --seed 44
python -m echorescue.dashboard
```

Dashboard: [http://127.0.0.1:8000](http://127.0.0.1:8000).

### 3. Explore the 3D research

- **Original ArduPilot simulation:** follow the [ROS 2 Jazzy / Gazebo Harmonic setup](docs/v0.14-3d-integration-baseline.md) and [portfolio flight guide](docs/portfolio-gazebo-demo.md).
- **Neural Navigation Lab:** follow the [separate lab setup](neural-nav-lab/README.md) and [Simulation Release 1.0 guide](neural-nav-lab/SIMULATION_RELEASE_1.md). The public snapshot includes source, selected evidence and fixtures; historical model execution requires separately archived checkpoints.
- **Research reproducibility:** the [public lab test selection](neural-nav-lab/tests/public-pytest.args) passed **562 cases** in the recorded snapshot. The full archival suite reported **761 passed and one documented pre-existing failure**. See the [release notes](docs/research-release-notes.md) for what is included and what requires archived inputs.

<details>
<summary>Run core quality checks</summary>

```bash
python -m pip install -e ".[dev]"
python -m pytest
python -m mypy src
python -m compileall -q src tests
```

The ROS workspace has separate build and test requirements; see the [3D environment documentation](docs/v0.14-3d-integration-baseline.md).

</details>

## Scope and limitations

- All vehicle results are from **simulation**, not aircraft trials or certification.
- The Gazebo environments are single-vehicle; multi-agent and multi-floor results belong to the deterministic simulator.
- The original camera milestone detects controlled simulation markers, not arbitrary people. Navigation Lab beacon evidence is synthetic; it is not general survivor detection.
- The frozen navigation results apply to the stated bounded scenarios, sensing and localization assumptions. Zero observed collisions in those trials does not imply universal collision freedom.
- Historical results, independent evaluations and unqualified research are deliberately separated. Missing archival checkpoints and fixtures limit full public reproduction.

## Author

**Ole Sendzik** — Electronic Information Engineering student and FPV pilot.

ECHORESCUE is an independent engineering portfolio and civilian search-and-rescue research project.

[GitHub profile](https://github.com/oleszik) · [Research manuscript](docs/navigation-research-paper.md)

Copyright © 2026 Ole Sendzik. All rights reserved. Public visibility is for portfolio, demonstration and evaluation purposes; this repository is not open source. See [LICENSE](LICENSE).
