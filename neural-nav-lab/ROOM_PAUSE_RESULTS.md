# Certified observation pauses — 3 December 2026

Status: **development only, not qualified**. Added and executed the observation
pause suggested by the preceding face-evidence experiment. It extends the tested
runs and lets the first room's search step finish, but no complete mission passes.
No PPO weights, application default, safety margin or physical condition changed.

## Implementation

`PauseAgent` requests a zero-input braking programme for at most 1.2 seconds when
visible provisional objects appear. It evaluates the full 18-control programme,
existing refuge admission, early-retreat constraint and observed-space condition.
If that test fails, the original planner runs. The independent, unchanged strict
face guard recomputes the submitted programme before execution; planner approval
is never sufficient. Stale sensing retains the existing freshness behavior.

The policy remembers 64 recently visited regions (1 m horizontally, 0.5 m
vertically). Each remembered region receives at most one bounded pause request.
Duplicate observations cannot prolong its deadline. This is a stationary sensing
pause, not a sensor rotation or new viewing position. It changes neither sensor
resolution nor hypothesis retirement. Trace records distinguish a requested
pause from an independently certified, actually selected braking programme.

The new evaluator rejects claimed pauses without an admitted zero programme,
zero safe command, bounded duration and bounded region memory. Seven new tests
cover deadline behavior, duplicate timing, region bounds, admission failure,
normal-planner fallback and forged execution witnesses.

## Paired mission results

CPU baseline and candidate use identical seeds, beacon settings, frozen PPO
weights and the strict face guard. Fresh seeds were fixed in the candidate
manifest before execution. Runs stop on the first uncertified admission. A
longer run is not a successful mission; the final uncertified cycle is included
in the step count. The native baseline is the retained preceding experiment.

| Case / seed / beacon | Baseline steps | Pause steps | Pause completed rooms | Certified pause cycles | Minimum body clearance |
|---|---:|---:|---:|---:|---:|
| CPU development / 34010000000 / absent | 16 | 35 | 1 | 11 | 0.975 m |
| CPU fresh / 44010000000 / absent | 11 | 152 | 1 | 27 | 0.937 m |
| CPU fresh / 44010000001 / present | 8 | 41 | 1 | 18 | 0.974 m |
| Native Gazebo development / 34010001000 / present | 24 | 34 | 1 | 6 | 0.957 m |

All six comparison/development runs have zero collisions and exactly
one reset. All fail `first_uncertified_admission`. None finishes full search,
return and settled home hold; none provides a qualifying close moving-occupant
encounter. The pause controller completes the first area/room search step, not
all three rooms. In the 152-step run it travels 5.10 m but ends near its start;
this demonstrates continued maneuvering, not successful traversal of the map.

All pause-execution audit checks pass. The physical collision/clearance results
do not establish the missing prospective refuge certificate. Guard thresholds
remain 0.65 m for timed motion and measured-refuge return, 1.0 m for new-refuge
reserve, with unchanged task and body-clearance gates. No uncertified pause is
forced; the usual fallback can still become uncertified and end the diagnostic.

## Timing

Mission runs were sequential, before the full pytest suite. Values below sum
planner and independent guard compute time. The 100 ms deadline remains a gate.

| Pause run | Median | p95 | Deadline misses |
|---|---:|---:|---:|
| CPU development | 96.2 ms | 123.1 ms | 15/35 |
| CPU fresh seed 44010000000 | 90.4 ms | 116.3 ms | 41/152 |
| CPU fresh seed 44010000001 | 68.4 ms | 130.9 ms | 5/41 |
| Native Gazebo | 49.9 ms | 128.9 ms | 7/34 |

These are short diagnostic measurements, not sustained real-time guarantees.
All four candidate runs still fail the compute deadline gate. Each failed
mission also fails full coverage, search/return/completion, close-encounter and
refuge-admission acceptance gates; see the independent audit JSON.

A separate cProfile replay reproduces the 152-step outcome. Its instrumented
mission takes 170.30 seconds; sensing/guard observation accounts for 136.04
cumulative seconds, including 104.31 in surface-tracker updates and 91.10 in the
uncertain-tracker update chain. These nested times overlap. The Python clustering
union-find calls its `root` function **4,306,600 times** (29.06 seconds self time).
Planner search consumes 6.49 cumulative seconds. Instrumentation strongly affects
these timings; the profile is excluded from the six-run acceptance comparison.
Raw data and function counts are retained in `results/room-pause/profiling/`.

## Validation and preservation

The seven targeted tests pass. Full suite: **607 passed, 1 failed in 72.07 seconds**.
The full-suite result is retained in
`experiments/room_pause_development_1/full-tests.log`; the historical rejected
geometry prototype's startup test remains a known failure. No old test or frozen
prototype was edited to mask that failure.

The candidate freezes **260 source inputs**, including the unchanged strict
guard. The prior 252-input candidate and all 1,244 preceding face-evidence files
are checked unchanged. All 135 frozen release inputs and original application
backups remain verified. The 7,962 installed immutable lab files verified before
this archive update. PPO SHA-256 remains
`9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.
The prior static-room 20/20 qualification and application default are preserved.
These preservation checks do not qualify the pause controller.

The sensor-only moving-warning cohort was not rerun: the guard and sensor code
are unchanged. Earlier warning results on identical sensor streams therefore
remain evidence for that guard, not a claim about warning coverage along these
new trajectories. New complete encounter missions are still required.

Primary evidence is `results/room-pause/development-audit.json`, raw mission
directories, the frozen candidate and source snapshot under
`experiments/room_pause_development_1`, and that directory's sealed `evidence.json`.

## Next useful experiment

Stationary observation pauses help initial ambiguity but do not reveal every
occluded face. The next controller change should seek a **different, certified
viewpoint when an unresolved cluster blocks the route**, with a measured return
backup, instead of repeatedly waiting at the same place. This has not been
implemented here. The completed profile identifies a concrete performance step:
replace the Python clustering union-find loop with equivalent compiled connected
components, proving that cluster membership and ordering remain identical before
rerunning warning and mission tests. Keep visible-object protection and the
independent guard intact. This optimization has not been implemented here.

## Reproduce

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, using new output
directories. Expected failed mission/full-suite commands return nonzero.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/room_faces_strict_mission.py --profile v16b --seed 44010000000 --beacon absent --stop-on-safety-failure --output /tmp/pause-baseline
.venv/bin/python scripts/room_pause_mission.py --profile v17 --seed 44010000000 --beacon absent --stop-on-safety-failure --output /tmp/pause-candidate
# Instrumented replay, separate from acceptance timing:
.venv/bin/python -m cProfile -o /tmp/pause.prof scripts/room_pause_mission.py --profile v17 --seed 44010000000 --beacon absent --stop-on-safety-failure --output /tmp/pause-profile
# Second fresh pair: seed 44010000001 and --beacon present.
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=observation_pause_reproduction
.venv/bin/python scripts/room_pause_mission.py --profile v17 --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output /tmp/pause-native
```

Native Gazebo needs local IPC access. All computation uses the local CPU; no paid
service is required.
