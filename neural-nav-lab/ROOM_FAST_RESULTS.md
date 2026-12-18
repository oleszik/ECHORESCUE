# Exact clustering acceleration — 3 December 2026

**Development only; no qualified replacement model.** The accelerator preserves
tested tracking/control behavior and reduces CPU compute overruns. Mission
admission failures remain, and the native Gazebo pair does not show improved
navigation. The original application default and frozen PPO weights are intact.

## Implementation

Moved the integer union-find/path-halving loop into a small local C++ library.
The original SciPy radius query, Python set edge order, union direction, final
root values and sorted component ordering are preserved. Root values affect
group ordering and assignment tie breaks; substituting arbitrary connected
component labels would not establish equivalent behavior.

`room_fast_uncertain_tracking.py` and `room_fast_surface_tracking.py` are separate
copies of the frozen trackers with only the clustering loop replaced. The new
guard uses the unchanged observation algorithm with the accelerated tracker,
including its freshness reset constructor. Planner and independent guard retain
separate tracker instances. There is no global monkey patch or shared planner
proof. Sensor inputs, connectivity radii, tracking thresholds, risk models,
admission rules, pause policy and physical/task gates are unchanged.

The library uses the existing local g++ 15.2.0 compiler, integer operations and
`-O3 -fPIC -shared`; no new downloaded dependencies were needed. Source, binary,
compiler command and hashes are archived. The binary is specific to this Ubuntu
VM/platform; the source and build command are supplied for rebuilding elsewhere.
The accelerated profile requires the library and does not silently substitute
the old tracker when it is missing.

## Exact measured-stream comparison

Four fixed seeds, 46009000000–003, two zones and paired static/occupied scenes
produce **1,920 frames in 16 sequences** with sensor noise, delay and repeated
scan timestamps. Both guards receive the same measured frames, velocity and
requested controls. Their execution order alternates each frame. Timing excludes
the comparison itself. All 1,920 frames match exactly for:

- Complete tracker state, track order, history, static spans and novelty evidence.
- Provisional states/hypotheses, retained risks, background witnesses and hazards.
- Forecast points, tracks and pose/time inputs.
- Selected programmes, predicted positions, commands and admission/certificate
  decisions and bounds.

| Guard-only measurement | Original | Accelerated |
|---|---:|---:|
| Median | 31.108 ms | 26.174 ms |
| p95 | 59.992 ms | 52.754 ms |
| Total paired runtime ratio | 1.145 × accelerated runtime | 1.000 |

Median guard time falls **15.9%**. Aggregate paired runtime falls 12.7%. This is
equivalence/performance evidence on these measured streams, not proof of perfect
obstacle detection. Existing guard perception limitations remain; no previously
failed safety/task cohort is reclassified as passed.

## CPU mission comparison

All three pairs execute sequentially with the same seeds, beacon settings, frozen
PPO and pause policy. Every pair has identical complete functional mission data,
including trajectory, controls, task events, coverage and safety outcomes.
Comparison excludes only profile/backend-marker fields and the three compute
timing fields; both digests are retained in `*-behavior*.json`.

| Seed / beacon | Original steps | Fast steps | Completed rooms | Collision |
|---|---:|---:|---:|---|
| 44010000000 / absent, development replay | 152 | 152 | 1 | No |
| 47010000000 / absent, fresh | 2 | 2 | 0 | No |
| 47010000001 / present, fresh | 2 | 2 | 0 | No |

The fresh failures are important: both implementations lack a certified refuge
almost immediately. Faster tracking does not resolve that initial admission
problem. Every run stops at its first uncertified admission, uses one reset,
and completes neither full search nor return/settled home hold. The 152-step pair
has identical minimum body clearance of 0.93745 m and identical 5.10 m path length.
It ends near its start rather than traversing all rooms.

Full-cycle measurements include planner plus independent guard:

| 152-step pair | Original | Accelerated |
|---|---:|---:|
| Median | 89.590 ms | 78.055 ms |
| p95 | 114.949 ms | 100.528 ms |
| Maximum | 131.202 ms | 146.377 ms |
| Cycles exceeding 100 ms | 41/152 | 9/152 |

Deadline misses fall **78.0%**, but nine remain and the accelerated maximum is
higher in this run. The hard deadline gate still fails. These short sequential
VM measurements do not establish hard real-time behavior. The two fresh pairs
are only two cycles each and are unsuitable for stable throughput estimates.
All mission timings were collected before the full pytest suite ran.

## Native Gazebo result

Sequential native runs use seed 34010001000, beacon present and isolated Gazebo
partitions. Neither completes a room or a full mission; both stop on uncertified
admission with zero collisions and one reset.

| Native diagnostic | Original | Accelerated |
|---|---:|---:|
| Steps before stop | 13 | 7 |
| Minimum body clearance | 0.979997 m | 0.980000 m |
| Full-cycle median | 27.589 ms | 64.284 ms |
| Full-cycle p95 | 115.554 ms | 92.007 ms |
| Maximum | 182.908 ms | 103.024 ms |
| Deadline misses | 1/13 | 1/7 |

**The native navigation outcome is not improved.** These short runs receive
different measured input histories: at step 2, sensor age is 0.26 versus 0.24 s
and measured positions differ. Input differences are recorded explicitly in
`native-input-differences.json`. This pair is not an identical-input replay and
cannot establish native behavior equivalence or stable native timing gains.
The earlier native 34-step result is not substituted for this new 13/7 pair.

## Tests and preservation

Nine new targeted tests pass: exact ordered roots, random clouds, radius-boundary
and duplicate-XY cases, invalid indices, complete tracker state, freshness reset,
unchanged observation-method AST and inherited acceptance gates.

Full suite: **616 passed, 1 failed in 70.45 seconds**. The unchanged historical
failure is
`tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`.
That rejected frozen prototype still fails its old startup acceptance. The new
accelerator tests pass. No old test or prototype was edited to hide the failure.

The accelerated candidate freezes **277 inputs** before equivalence and fresh
mission runs. All 260 parent inputs, 308 preceding pause-evidence files and 135
frozen release inputs are verified unchanged. Before installation, all 8,244
previously installed immutable lab files verified. Application preservation
reports no unexpected edits; the existing default and static-room 20/20 result
remain. PPO SHA-256 is still
`9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.
No AI weights were trained in this implementation/performance experiment.

Primary evidence: `experiments/room_fast_equivalence_1`, the frozen candidate and
source snapshot under `experiments/room_fast_development_1`, raw missions and
`development-audit.json` under `results/room-fast`, and the separately sealed
`experiments/room_fast_development_1/evidence.json`.

## Next useful work

Investigate the fresh step-2 admission failures and distinguish initially
uncertifiable conditions from recoverable surface ambiguity. Where a certified
move exists, choose a different observation viewpoint with an independently
checked return backup. Do not force a pause or erase visible-object risk where
no admissible action exists. This viewpoint controller has not been implemented
here. The remaining deadline misses also need further profiling and validation.

## Reproduce

From `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, use empty output
directories. Existing failure gates intentionally produce nonzero exit codes.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python scripts/build_ordered_components.py
.venv/bin/python -m pytest -q
.venv/bin/python scripts/benchmark_room_fast.py --seed 46009000000 --output /tmp/fast-equivalence
.venv/bin/python scripts/room_pause_mission.py --profile v17 --seed 44010000000 --beacon absent --stop-on-safety-failure --output /tmp/fast-baseline
.venv/bin/python scripts/room_fast_mission.py --profile v18 --seed 44010000000 --beacon absent --stop-on-safety-failure --output /tmp/fast-candidate
.venv/bin/python scripts/compare_room_fast_missions.py /tmp/fast-baseline /tmp/fast-candidate --output /tmp/fast-behavior.json
# Fresh pairs: seeds 47010000000/absent and 47010000001/present.
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=fast_native_reproduction
.venv/bin/python scripts/room_fast_mission.py --profile v18 --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output /tmp/fast-native
```

The archived binary/build hashes identify this compiler/platform. Rebuilding
with a different compiler can change those hashes and requires a new candidate
manifest and revalidation. Native Gazebo requires local IPC access. All work uses
local CPU resources and existing system dependencies; no paid services are used.
