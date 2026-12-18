# Timed navigation and braking backups — development only

3 December 2026. This is a new experimental controller, not a qualified model or a replacement for the application default. The PPO weights remain frozen; no new weight training or cloud resources were used.

## Implementation

`room_timed_navigation.py` searches short, continuous 3D velocity sequences against time-indexed measured obstacle forecasts. The static occupancy route supplies guidance rather than a union of every future moving-obstacle position. The local search uses four 0.3-second motion segments followed by braking. It retains spatially distinct branches and checks observed space along the complete proposed programme.

`room_timed_safety.py` independently evaluates every submitted programme using its own sensor processing and forecast. It accepts only matching first commands, bounded setpoints, and validated braking suffixes. A previously accepted tail is shifted and revalidated against new observations when a new proposal fails. Malformed proposals are rejected. Stale sensing revokes the backup and commands zero; it does not pretend the resulting hold is certified. When all sampled backups fail, best-effort actions remain explicitly uncertified and fail qualification.

## Certificate change and limits

This version explicitly changes the certificate from repeating a constant command for 1.8 seconds to **18 time-indexed 0.1-second velocity setpoints**. The final six setpoints must be zero; predicted terminal speed must be at most 0.15 m/s. The minimum model clearance must remain at least 0.65 m under both the normal forecast and the inherited detection-loss forecast. All static points, uncertain risks, raw hazards, acceleration limits and geofence checks remain. Moving tracks retain the parent's conservative horizontal clearance model. The real body-clearance gate remains 0.20 m; all coverage, physical entry, beacon, return and stability requirements remain unchanged.

A stopped endpoint is **not an invariant safe refuge**. A finite forecast and a freshly revalidated tail do not establish recursive feasibility, infinite-time safety, or actual collision avoidance. Actor-model error, new detections, tracking changes and localization error can invalidate the next certificate. Independent agreement is an implementation consistency check, not physical validation. This distinction is material: the development simulations failed.

Old cohorts retain their original definitions and results. The new logs include `constant_command_reference_bound_m` for comparison, but this is not the new programme certificate. Do not mix the two definitions or present these development replays as fresh holdout evidence.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export PYTHONPATH="$PWD"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
.venv/bin/python -m pytest -q
.venv/bin/python scripts/room_timed_mission.py --seed 34010000001 --beacon present --output results/room-timed/reproduce-cpu-1
.venv/bin/python scripts/room_timed_mission.py --seed 34010000000 --beacon absent --output results/room-timed/reproduce-cpu-2
```

Native Gazebo development replay:

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_room_timed_reproduce
.venv/bin/python scripts/room_timed_mission.py --backend native --seed 34010001000 --beacon present --output results/room-timed/reproduce-native-1
```

Use a new output directory per replay. `--resume` accepts only an identical recorded source/model identity. The runner resets the plant exactly once per mission; it never teleports between legs. Source snapshots and SHA-256 identities are under `experiments/room_timed_development_1`.

First-failure diagnostic (CPU development replay):

```bash
.venv/bin/python scripts/diagnose_room_timed.py --seed 34010000001 --output results/room-timed/reproduce-diagnostic
```

This stops at the first uncertified actual-guard step and evaluates 31,205 two-direction programmes with five switch times and a braking suffix. It saves the complete measured forecast state. A failed finite library is not a proof of global control infeasibility.

## Actual results

The full suite passed 502 tests in 71.94 seconds, followed by two additional independent-observation/changing-direction regressions passing in 0.51 seconds. The latter confirms the guard rejects a plan accepted under different sensor geometry and accepts a valid direction reversal plus braking.

The first CPU replay (seed 34010000001, beacon present) failed at step 1107: two rooms, collision, no return, 157 uncertified controls, minimum audited body clearance 0.033470 m. The first uncertified step was 313, bound 0.630193 m. The Gazebo replay (seed 34010001000, beacon present) failed at step 605: two rooms, wall contact, no return, 132 uncertified controls, minimum audited body clearance -0.000651 m. Its first uncertified step was 287, bound 0.634589 m.

Both completed runs had exactly zero maximum discrepancy between the actual guard's selected-plan bound and the independent forecast recheck. Their maximum predicted terminal speeds were 0.099593 and 0.102125 m/s respectively. These successes do not cancel the physical and certificate failures. The old constant-command reference fell below 0.65 m on 424 CPU and 296 native controls, illustrating why the certificate change must remain explicit.

The second CPU replay (seed 34010000000, beacon absent) finished all three rooms, the correct search result and a stable return at step 1967, without a collision. Home error was 0.029102 m. It still **failed qualification**: minimum body clearance was 0.060744 m against the unchanged 0.20 m gate, and 356 controls lacked a clearance certificate. Its minimum timed bound was -0.428107 m. Independent recheck error was again exactly zero; 773 controls violated the old constant-command reference. This is a task-completion result, not a safe-model success.

| Development replay | Steps | Rooms | Returned | Collision | Min. body clearance | All gates |
|---|---:|---:|---|---|---:|---|
| CPU 34010000001, present | 1107 | 2/3 | no | yes | 0.033470 m | fail |
| CPU 34010000000, absent | 1967 | 3/3 | yes | no | 0.060744 m | fail |
| Gazebo 34010001000, present | 605 | 2/3 | no | yes | -0.000651 m | fail |

Wall times including initialization under concurrent local workload were 274.36, 637.54 and 211.04 seconds respectively. There were **zero qualifying cases out of three completed development replays**, plus the two interrupted v11 follow-ups described below. These are retained development seeds, not estimates of held-out success rates. Full traces and gate verdicts are in `results/room-timed/development-summary.json`; interrupted follow-ups are in `results/room-turning/development-summary.json`.

## Next useful work

Replace the endpoint-stop heuristic with an admission check for a robustly reachable refuge or return corridor before entering an actor's conflict region. Establish the assumed bounds on actor motion and observation loss, check whether a safe crossing exists under those bounds, and validate recovery from newly appearing hazards. More PPO training is unlikely to repair a missing feasible safety backup. Run a fresh immutable CPU/native cohort only after development missions pass the unchanged physical and task requirements.

## Turning-backup follow-up (v11)

The retained CPU first-failure state disproved the narrower library's apparent infeasibility: 358 of 31,205 sampled two-direction programmes passed **the same certificate**, with a best sampled bound of 0.670403 m. This is a concrete search limitation, not evidence that the scene itself was unsolvable. The complete measured snapshot is retained in `experiments/room_timed_development_1/first_failure_snapshot.json`; `tests/test_room_turning.py` checks that the original guard fails this state and the expanded guard certifies a turning backup without changing thresholds.

The separate `room_turning_*` v11 controller adds pairs of 79 primitive directions at five possible switch times only when the original library has no valid backup. It independently validates every candidate and retains explicit failure when none passes. The source identity pins 109 inputs. All **506 tests passed in 77.99 seconds** after this change.

On the saved failure state, three local timing measurements gave the old guard 0.10535–0.11245 seconds with no certificate, versus **2.84222–2.92702 seconds** for the expanded guard with a certificate (bound 0.657878 m; 6,241 programmes checked before finding a valid group). These measurements ran under concurrent simulation workload; they are not a worst-case timing guarantee. The expanded search is unsuitable for a 0.1-second control deadline.

The new full-mission replays were deliberately interrupted after telemetry recorded `two_direction_best_effort`, which is emitted only when the sampled libraries have no certified programme. CPU telemetry was retained through step 321 and native telemetry through step 293. These are **incomplete, interrupted development runs**, not completed benchmarks, successes, or additional holdout cases. Their JSON interruption records preserve the reason, last recorded step and telemetry hash. Both runners exited with code 130 and their cleanup handlers closed their environments. No failed case was replaced or promoted.

Reproduce the expanded development controller with a fresh output directory:

```bash
.venv/bin/python scripts/room_turning_mission.py --seed 34010000001 --beacon present --output results/room-turning/reproduce-cpu
# After sourcing ROS and assigning a distinct GZ_PARTITION as above:
.venv/bin/python scripts/room_turning_mission.py --backend native --seed 34010001000 --beacon present --output results/room-turning/reproduce-native
.venv/bin/python scripts/benchmark_room_turning_guard.py --output results/room-turning/reproduce-guard-benchmark.json
```

The useful next change must address both **early admission to states with a reachable safe exit** and **bounded computation time**. The brute-force library is retained as a diagnostic oracle and regression reference; passing one saved state does not establish a good flight model. No fresh qualification cohort was launched for either failed development controller.
