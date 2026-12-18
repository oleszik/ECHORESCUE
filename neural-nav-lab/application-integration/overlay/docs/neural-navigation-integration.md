# Qualified neural navigation in EchoRescue

The application now exposes the frozen single-drone Simulation Release 1.0 through its CLI and dashboard. This is an explicit simulation mode; grid missions and ArduPilot flight controls retain their previous behavior. Native simulation uses the lab's drone controller, not the ArduPilot mission controller. The existing flight timing gate is not closed by this integration.

From the EchoRescue repository root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural status
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural run
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural run --profile near --family crossing_loss
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural watch
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.dashboard --port 8000
```

Open http://127.0.0.1:8000/neural-navigation for measured 3D LiDAR and acoustic returns, the planned route, flown trail, recovery mode and final command audit. Drag the view to rotate it. Completed CPU runs have a telemetry timeline. The local page now provides Start mission, Stop simulation and replay controls; terminal commands remain available. Native `watch` opens Gazebo with its own live sensor/map/route overlay and persistent room cutaway. The CPU page labels its backend explicitly; it does not present CPU telemetry as Gazebo telemetry.

The application launches the installed lab interpreter, verifies the bridge against its installation manifest, and the worker verifies frozen source, model and evidence before loading the controller. The normal application does not acquire PyTorch/ROS dependencies. CPU runs are serialized by a nonblocking file lock; a second launch fails instead of overwriting active telemetry. Each run writes a unique JSON artifact under `artifacts/neural-navigation`, plus atomically updated `latest.json`. Failed runs return a nonzero exit status. Stale telemetry is labeled after ten seconds without updates; a completed run is labeled recorded rather than live.

CPU profile/family names are validated against the frozen catalog. The static adapter uses the same half-scale action convention as qualification. Native viewing supports the qualified `near` cases and `v6` doorway/two-crossing cases. Model weights and the 135 frozen release files remain unchanged.

The original application had local modifications before integration. Exact backups of the three edited application files and their hashes are stored under `artifacts/neural-navigation-integration/before`. `integration-manifest.json` records only the explicit integration changes. The historical lab preservation check will now report these three authorized file edits; it must not be re-baselined to hide them. Use the integration preservation verifier from the authoring lab to check the declared changes and all remaining original files.

This integration does not qualify neural guidance for grid rescue assignment, unknown real buildings, ArduPilot/SITL missions or aircraft. Application-level navigation acceptance is demonstrated by CPU mission runs and native Gazebo viewing. Rescue/exploration logic remains separate.

## Complete assigned-zone search and return

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --beacon absent
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --backend native
```

The last command runs native Gazebo headlessly and streams measured mission telemetry to this same dashboard. Both backends preserve the plant, map, sensor clocks and obstacle motion throughout outbound travel, a two-second search, return, braking and a two-second stationary hold. There is one reset at mission start, no mid-mission reset or teleport. Home is the recorded estimated starting pose. Three distinct fresh synthetic distress packets confirm the beacon; the negative case completes search without inventing a finding. The simulated signal has bounded line of sight/range and independent reception noise, with no false positives in this model. It is not human detection or realistic acoustic propagation.

The mission executive has explicit outbound/return deadlines and a bounded braking phase. Collisions and time-limit termination fail the mission. The existing learned controller and independent safety controller are unchanged. A completed search without a beacon is a valid negative result if the drone returns and settles. `mission` supports the V6 and near-conflict profiles, with `doorway` and `crossing_loss` as their defaults. CPU qualification and native qualification for this new executive are recorded separately from the original one-way navigation release.

Protocol 2 uses only measured position for executive arrival decisions. Simulator arrival remains a plant-adapter leg event and an evaluator outcome, not an input that chooses a mission phase. Its fresh 24-CPU/8-native mission results and any failed cases are recorded in `projects/neural_navigation/SEARCH_RETURN_RESULTS.md`. The first candidate/cohort was withdrawn before acceptance because its executive consumed the simulator's arrival flag; its partial data remain archived. The original one-way controller qualification is separate.

Dashboard mission controls are documented in [dashboard-simulation-controls.md](dashboard-simulation-controls.md). Stop cancels a dashboard-owned run and its simulator processes; replay Play/Pause affects only recorded visualization.
