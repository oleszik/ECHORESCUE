# EchoRescue application integration — actual results

The qualified single-drone Simulation Release 1.0 is integrated into the application through `echorescue neural status`, `run` and `watch`, with a dedicated read-only dashboard at http://127.0.0.1:8000/neural-navigation.

- Full application regression: **763 passed, 2 skipped**. Final boundary checks: 6 passed; combined integration/dashboard tests: 36 passed.
- Navigation regression: **112 passed**. The existing 135 frozen controller files and policy checksum are unchanged.
- Application CPU doorway: goal reached in 335 steps, no collision, command audit passed.
- Application CPU crossing with LiDAR outage: goal reached in 187 steps, no collision, command audit passed.
- Native doorway through the application command: goal reached in 322 steps, no collision, command audit passed; minimum body clearance 0.378 m. Native timing/step counts differ from CPU runs.
- Five enclosing room surfaces hidden, zero still visible; measured sensor/map/route overlay active.
- Duplicate CPU and native launches rejected. Historical telemetry, route rotation and sensor toggles checked in the browser.
- Exactly three original app files edited; exact originals backed up. The other 361 original app files and all 13 original workspace files are unchanged. No unexpected fingerprint changes.

The first broad test invocation lacked the repository's local Node executable on PATH and reported 13 missing-Node failures. Running the project's existing `scripts/run_offline_tests.sh` resolved all of them without changing application behavior. An earlier attempt with the ML environment lacked OpenCV; the app tests use their configured `.venv-ros2` environment instead. No dependencies were installed.

[Application usage](application-integration/overlay/docs/neural-navigation-integration.md) · [Acceptance evidence](application-integration/evidence/summary.json) · [Reviewable patch](application-integration/application.patch)

The frozen release archive remains unchanged; this application adapter is a separate additive integration. Native `watch` uses the lab's simulator controller. It does not substitute neural commands into ArduPilot or qualify flight hardware, grid rescue behavior, multiple drones or realistic acoustic propagation.

Next: use the integrated demonstration and assess how navigation should serve application rescue tasks. A separate explicit mission-level evaluation would be needed before connecting it to survivor-search decisions; further model training is not required to use this release.

![Integrated measured perception and route](results/application-integration-view.png)
