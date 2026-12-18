> Update 2026-11-28: the eight type-check errors described below are resolved; see [verified maintenance results](TYPECHECK_MAINTENANCE_RESULTS.md).

# Dashboard simulation controls — actual acceptance

The local neural navigation page now starts and stops the frozen assigned-zone search-and-return simulator. Scenario, CPU/native backend, beacon state and exact integer seed are selectable. The page exposes only supported settings, rejects duplicate starts and owns only jobs it launches. Native mission choices remain doorway and crossing with LiDAR outage; the two-crossing mission is CPU-only.

## Executed checks

- **778 application tests passed, 2 skipped**. Final controls/dashboard regression: **51 passed**.
- A browser-launched CPU beacon-present mission completed, returned home, settled and passed its command audit without collision.
- A second CPU mission was cancelled from the page and recorded as stopped, not successful.
- A native Gazebo mission was launched from the page and stopped after real sensor/physics updates. All five captured process-group members (launcher, mission worker, Gazebo server and multiprocessing helpers) exited. No active survivors remained.
- A browser-launched CPU beacon-absent mission completed, correctly reported no beacon, returned, settled and passed its command audit without collision.
- Replay Play/Pause and 4×/0.5× selection were exercised in the browser. At half speed, playback advanced from frame 0; Pause held frame 22 / step 89 across subsequent status refreshes. Replay controls do not issue simulator commands.
- Local token/origin validation, malformed requests, unsupported settings, changed worker source, external-worker locking, cross-dashboard locking, group cancellation and graceful close were tested.

The control and CLI bridge modules pass mypy. The local repo-wide check still reports **8 errors in two files outside this change**: missing annotations in `evidence_dwell.py`, plus the installed `pymavlink` typing/ignore mismatch in `sim_integration.py`. Exact output is retained; the whole-repo type check is not claimed to pass.

The navigation controller's 135 frozen files, the mission executive's 4 frozen files and policy checksum remain unchanged. No model training, cloud resources or new dependencies were used. These are UI/process acceptance checks, not a new model qualification cohort. Prior navigation/mission benchmark verdicts and release archives are retained.

## Use

Open http://127.0.0.1:8000/neural-navigation. Choose settings and press **Start mission**. **Stop simulation** cancels only this dashboard's run. After completion, use **Play replay**, **Pause replay**, the timeline and playback speed. Start/Stop control the local simulator; replay controls change only visualization. There is no aircraft control endpoint.

Start the dashboard from the repository root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.dashboard --port 8000
scripts/run_offline_tests.sh tests/test_neural_controls.py tests/test_neural_navigation.py tests/test_replay_dashboard.py -q
```

A dashboard bound outside loopback has controls disabled. Graceful shutdown cleans up owned jobs. An abruptly killed server does not adopt the old worker on restart; the worker lock still prevents duplicate launches. Completed run telemetry remains available. Cancellation is not pause, landing or a successful return.

[Application guide](application-integration/overlay/docs/dashboard-simulation-controls.md) · [Exact acceptance summary](results/dashboard-controls/summary.json) · [Reviewable application patch](application-integration/application.patch)

Next: resolve the eight existing repo-wide type-check errors before claiming a fully green local type gate. Further model training is not required for these controls.

![Simulation controls with completed mission](results/dashboard-controls/controls-completed.png)

![Paused replay](results/dashboard-controls/replay-paused.png)
