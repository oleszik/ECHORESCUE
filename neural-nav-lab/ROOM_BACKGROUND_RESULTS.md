# Measured-surface background memory — 3 December 2026

Status: development only, not qualified. The selected candidate is
`room_traffic_background_patches_v15b`. No PPO weights were updated and the
application default remains unchanged. This work addresses excessive static
clutter caution in the moving-occupant room mission.

## Implementation

Added bounded, independently maintained measured-surface memory and object-owned
observation patches. References mature across separate scans; moving tracks,
raw hazards and observed free space invalidate evidence. Only additional
provisional hypotheses can be retired. Confirmed/uncertain parent tracks and
the measured static collision cloud remain active. Cached patches retain their
original observation time and cannot borrow nearby wall points to erase a
different object's risk. Trace witnesses and independent evaluation expose
every retirement. No world labels or evaluator actor positions enter the guard.

Four prototypes were tested. The first solved the saved startup replay but
regressed moving-occupant coverage by matching nearby surfaces to retained
objects. The second requires object-owned patches and was selected before fresh
validation. Segment-based surface interpolation and structural geometry variants
also regressed moving-occupant coverage and were rejected. Their evidence remains
available; none is promoted.

## Scan results

Each cohort contains four seeds, two zones, and paired static/occupied scenes:
1,920 correlated scans, including 960 static scans. False hold means a zero-control
programme is refused where the measured static cloud alone permits it. This is
a negative-control metric, not mission success. Actor matching uses evaluator
positions only and measures warning coverage, not detection precision.

| Cohort / prototype | False holds, baseline → candidate | After warmup | Actor coverage does not regress | Overall gate |
|---|---:|---:|---|---|
| Development / nearby-patch prototype 1 | 101 → 49 | 60 → 8 | No | Fail |
| Development / selected object-owned prototype 2 | 101 → 56 | 60 → 15 | Yes | Pass |
| Development / surface prototype 3 | 101 → 67 | 60 → 26 | No | Fail |
| Development / geometry prototype 4 | 101 → 67 | 60 → 26 | No | Fail |
| Fresh seeds 40009000000–003 / selected prototype 2 | 162 → 113 | 122 → 73 | Yes | Fail |

Development moving-positive sequences retain 443/480 matched warning scans in
both baseline and selected candidate. Fresh sequences retain 480/480 in both.
Fresh validation fails because one static scan has a visible provisional hypothesis
with an observation span of at least 1.5 seconds; the required count is zero. No confirmed-motion or raw-hazard
false warning was recorded in either cohort's static controls. The reduction in
false holds is 30.2% on fresh seeds, but substantial false caution remains.

## Executed flight diagnostics

Both selected-candidate runs terminate at the first uncertified admission. They
are partial diagnostic flights, not successful search, return or encounter tests.

| Backend | Seed / beacon | Steps | Collision | Minimum body clearance | Completed rooms |
|---|---|---:|---|---:|---:|
| CPU | 34010000000 / absent | 12 | No | 0.995 m | 0 |
| Native Gazebo | 34010001000 / present | 12 | No | 0.980 m | 0 |

Both use one reset, complete neither search nor return, and stop with
`first_uncertified_admission`. Their minimum finite timed-plan bounds are 1.157 m
and 1.150 m, but those bounds do not establish the required refuge admission.
CPU total planner/guard median/p95/max times are 96.9/170.0/172.6 ms, with 6/12
deadline misses; Gazebo times are 37.7/154.9/180.7 ms with 5/12 misses. These runs
overlapped the full pytest suite, so timings are observed under contention and
are not isolated throughput benchmarks. The 100 ms gate remains enforced.

The earlier prototype-1 CPU diagnostic reaches step 45 before the same admission
failure, with no collision. Its longer run does not outweigh its scan regression.

## Tests and unresolved cause

Full suite: **581 passed, 1 failed in 83.17 seconds**. The failing test is
`tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`.
It remains a real failure; it is not skipped or marked expected. The saved
12-observation startup replay still refuses step 12 for the selected candidate
and both structural variants.

The diagnostic identifies a cluster containing observations of two faces of a
wall. Its changing visible centroid resembles motion, blocking learning of the
missing wall face. Nearby confirmed wall samples cannot safely establish that
the entire original patch is static. Retiring it using nearby current geometry
was exactly the shortcut that regressed actor coverage in prototype 1.

The useful next change is sensor-evidence association that keeps separate wall
faces and their visibility histories, with independent moving-object negatives.
First make the saved startup acceptance pass without losing warning coverage;
then run new scan seeds and full CPU/Gazebo missions. Resolve control-budget
overruns with isolated measurements before qualification. Additional PPO training
alone does not fix this guard evidence problem. No physical safety, task,
clearance, speed or geometry requirement was relaxed.

## Evidence and preservation

`experiments/room_background_development_1/candidate.json` freezes 229 source
inputs before fresh validation. Its parent freezes 196 inputs; both verified
unchanged. All 135 frozen release inputs verified unchanged. PPO SHA-256 remains
`9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.
The previously installed 5,569 immutable lab artifacts verified before archival.
The application preservation checker reports no unexpected changes and verifies
exact backups. The application still reports the prior static-room result 20/20
and its existing multi-mission default. This is not qualification of this candidate.

Primary evidence: `results/room-background/development-audit.json`, raw mission
directories, `experiments/room_background_perception_{1,2,3,4}`,
`experiments/room_background_perception_validation_1`, the saved replay fixture,
and `experiments/room_background_development_1/full-tests.log`.
`evidence.json` in that development directory hashes retained results and reports.

## Reproduce

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/replay_room_background_patches.py --output /tmp/background-replay-reproduction.json
.venv/bin/python scripts/benchmark_room_background_patches.py --seed 40009000000 --output /tmp/background-fresh-reproduction
.venv/bin/python scripts/room_background_patches_mission.py --profile v15b --seed 34010000000 --beacon absent --stop-on-safety-failure --output /tmp/background-cpu-reproduction
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=background_native_reproduction
.venv/bin/python scripts/room_background_patches_mission.py --profile v15b --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output /tmp/background-native-reproduction
```

Use a new empty output directory for each benchmark/mission. Failure exit codes
are expected for this unqualified candidate. Native Gazebo requires
local IPC access. These commands use the existing local CPU environment.
