# Dashboard simulation controls

Open http://127.0.0.1:8000/neural-navigation and use **Simulation controls**. Choose a scenario, CPU or native Gazebo backend, beacon present/absent and a reproducible integer seed. **Start mission** launches the qualified assigned-zone search-and-return executive. Native Gazebo streams measured telemetry to the page. Enable **Open live Gazebo window** for the full mission viewer; otherwise it runs headlessly. Two-crossing missions are available on CPU; native mission scope is doorway and crossing with LiDAR outage.

**Stop simulation** cancels the current dashboard-owned run, cleans up its process group and releases the mission lock. A stopped run is labeled cancelled, never counted as a successful mission. Stop is not pause, return-to-home or aircraft landing. Jobs started from a terminal or another dashboard are not owned or stopped by this page. A second start is rejected until the active run has ended and cleanup completes.

After a completed mission, use **Play replay / Pause replay**, the timeline, and 0.5×–4× playback speed. Replay playback changes only the recorded visualization; it does not pause physics or issue commands to a running simulator. Live telemetry follows the latest run. Previous telemetry is retained and labeled while a new worker starts.

Controls are enabled only on a dashboard bound to loopback. JSON requests require the page's session token and matching local origin; settings are validated against fixed simulator choices. No endpoint accepts a command, file path or process ID. The server owns only processes it launched. Graceful dashboard shutdown cancels its active run. On an abrupt server crash, the worker lock still blocks duplicate missions, but a restarted dashboard does not adopt the old process as its own.

Run from the repository root with `PYTHONPATH=src .venv-ros2/bin/python -m echorescue.dashboard --port 8000`. Existing CLI missions, grid replays, original file backups, learned model weights and both frozen navigation/mission protocols remain unchanged. New controller job logs and terminal state are stored under `artifacts/neural-navigation/dashboard-jobs`.

## Live window for full missions

Choose Native Gazebo and enable Open live Gazebo window. The enclosing walls/ceiling are hidden only in the GUI; floor, obstacles, contacts, physics and server-side LiDAR stay intact. The separate mission panel shows measured LiDAR/acoustic returns, requested route, flown trail, mission phase, recovery mode and the current navigation goal (search area outbound, home on return).

Mission control waits for the cutaway to initialize. Closing the main Gazebo window during a mission cancels it and cleans up the owned server/helpers. When a verified mission completes, its native scene stays paused for inspection; the dashboard offers **Close Gazebo view**. That closes the viewer and releases the job without invalidating the completed mission. An interrupt exit code can describe viewer closure after successful mission completion; the saved mission audit remains authoritative. The worker lock is retained during inspection so another CLI job cannot replace its telemetry.

Browser replay affects only recorded browser visualization; it does not rewind the paused Gazebo world. The initial and completed native-window screenshots are saved in the mission's `gazebo-view` directory. This viewer supports one fresh mission at a time rather than batch/resume evaluation.

Equivalent CLI: `PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --backend native --gazebo-window`. The original `neural watch` one-way viewer remains available and unchanged.

## Three-area mission

Check **Search three areas before returning** to inspect the assigned destination
and two sites offset 1.5 metres to either side, then return and settle at home.
The dashboard displays the number of completed searches. Each site requires
arrival and its own bounded search dwell; incomplete coverage fails even when a
safe return succeeds. Confirmed beacon detections remain recorded, while partial
packet counts never combine across sites. The plant resets once at mission start.

This is a bounded destination-room extension using the unchanged frozen flight
controller. After the 40-mission held-out cohort passes and its installed evidence
and candidate hashes verify, this is the default for doorway and crossing with
LiDAR outage. Other scenarios retain their original default. It does not discover rooms or certify whole-building coverage. The
existing qualification figures refer to the original single-area mission. Clear
the checkbox to select that mode, or pass `--single-area` on the command line. Native viewing and cancellation work as
before.

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --multi-area --backend native --gazebo-window
```

See `projects/neural_navigation/MULTI_AREA_RESULTS.md` for measured results,
retained development failures, scope and reproduction commands.

### Guarded default and rollback

The three-area default requires intact installed holdout protocol/verdict hashes,
40 completed passing episodes, zero collisions and matching candidate sources.
Missing, incomplete or altered evidence retains the original default. Explicit
`--multi-area` remains available for evaluation; `--single-area` selects the
original qualified mission. The dashboard unchecks and disables the three-area
option for the CPU two-crossing scenario, which this cohort did not evaluate.

The new default changes the mission executive, not the trained PPO model, safety
controller or original single-area implementation. See
`projects/neural_navigation/MULTI_AREA_HOLDOUT_RESULTS.md` for the frozen cohort.

## Connected rooms and coverage (experimental)

Choose **Connected rooms + coverage (experimental)** to inspect three connected
rooms with offset doorways and return through the entered rooms. This mode uses
a supplied floor plan with room bounds and doorway staging points. The existing
validated three-area default stays in place for doorway and outage scenarios.

A room counts as searched after measured entry, a search dwell, and at least 85%
horizontal LiDAR coverage of its interior grid. Blue floor cells show observations;
the flight-state panel reports each room's percentage and completed room count.
Each cell needs three distinct fresh scans. The evaluator separately checks actual
room entry and at least 80% truth-based visibility coverage. This is visibility at
flight height; visual survivor detection and full 3D volume coverage remain separate
capabilities. Unknown-floor-plan discovery is outside this initial implementation.

The room scenario has static interior walls. The cutaway removes the outer walls
from the viewer while preserving all collisions and sensor occlusion. Native
viewing, cancellation, replay and paused inspection work as for other missions.

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --room-exploration --backend native --gazebo-window
```

Use the room flag on its own; the three-area checkbox does not apply to this mode.
Results, preserved failed candidates and commands are documented in
`projects/neural_navigation/ROOM_EXPLORATION_RESULTS.md`.

### Unseen-layout and clutter validation

The fixed 20-mission clutter cohort passed **2/20**, with zero observed collisions.
Ten missions failed to finish the room searches; eight completed the searches but
did not complete return. All command audits passed. Room exploration remains
experimental; the validated three-area default is unchanged.

A stationary-sensor diagnostic found that repeated missed LiDAR hits encoded as
maximum-range returns can inflate horizontal coverage through occluding walls.
Room entry and evaluator coverage gates prevented false full-mission passes, but
the displayed percentage alone is insufficient evidence of search completion.
The dashboard reports the clutter outcome separately from earlier qualifications.

See `projects/neural_navigation/ROOM_CLUTTER_HOLDOUT_RESULTS.md` for every result,
source fingerprints, failure traces and reproducible commands. A new candidate
must fix uncertain-return coverage handling and navigation recovery before a new
untouched cohort is used for promotion.

## Revised static-room recovery candidate

Choose **Cluttered rooms · revised static recovery (experimental)** for the revised
candidate. The original room mode and its failed 2/20 clutter evaluation remain
available separately. The revised frozen candidate passed **20/20 fresh missions**
(16 CPU, 4 native), with zero collisions, approximately 0.54 m minimum observed body clearance,
and at most 5.3 percentage points of coverage overstatement against the evaluator.
These are separate cohorts with different seeds.

The revision excludes uncertain maximum-range/no-return readings from free-space
votes and mapping. It plans to a free point within the existing arrival region,
tries alternative inspection sites after a measured stall, and returns along its
measured outbound trail. It retains the original room-entry, coverage and home
settling requirements. No PPO weights changed.

This option uses a **new static-room-only independent collision guard**, with a
1.8-second rollout, 0.75 m nominal clearance and 0.65 m hard moving-command floor.
It retains freshness gates, conservative holds, reacquisition and speed caps.
Moving occupants are outside this profile; the previously qualified moving-traffic
controller and three-area default remain unchanged. This profile does not inherit
their moving-actor qualification.

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --room-recovery --family clutter --backend native --gazebo-window
```

`--family clear` supports empty-room regression with the revised profile. The
room-recovery flag is separate from `--room-exploration` and `--multi-area`.
See `projects/neural_navigation/ROOM_RECOVERY_RESULTS.md` for all source hashes,
strict gates, development failures, independent trace checks and replay commands.
