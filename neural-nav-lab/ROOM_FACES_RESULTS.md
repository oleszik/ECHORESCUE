# Face evidence and visible-object protection — 3 December 2026

**Development only; neither new candidate is qualified.** The saved startup
failure is resolved in both variants, but complete missions still fail. The
existing qualified model/application default is preserved; no PPO weights were
trained or replaced in this experiment.

## Implemented

Added `FaceEvidence`: a bounded quarantine of 16 measured scan histories. A
candidate's original owned patch must fit one face and have at least four
separate supporting scans spanning 0.7 seconds, stable plane position and
observed endpoints. Mixed corners cannot inherit a neighboring wall's history.
Motion evidence and raw hazards clear references. Positive evidence predates
the current control frame; current measured free-space evidence vetoes it.
No actor positions, simulator object labels or scene geometry enter the guard.

The sensor pipeline encodes 4% random beam dropouts as range 10. Consequently,
the new free-space test requires an actual finite hit below 9.9 m beyond the
old point and a ray passing within 4 cm of it. A maximum-range return alone
cannot prove free space. Existing frozen collision-cloud and sensor code remain
unchanged.

The initial `v16` face-memory profile inherited the earlier background filter.
Fresh validation exposed four missed actor warnings. A three-guard attribution
replay showed the same four misses in the inherited patch filter: a currently
visible object was being called background. Those results remain archived.

The stricter **`room_traffic_faces_strict_v16b`** variant restores all provisional
hypotheses from the robust bank before applying its own rule. It always retains
visible/current objects. Only unobserved, retained hypotheses with their own
stationary-face evidence can be retired. It rejects the ancestor's background
map as sufficient retirement evidence. Parent motion tracks, raw hazards,
measured collision points, physical/task gates and clearance margins remain.
Independent evaluation validates face-history witnesses and retained-patch use.

## Startup and automated tests

Both new profiles certify all 12 saved startup observations, including step 12.
They retain the unverified mixed corner near `[2.985, 1.363]`; recognition of the
separately observed stationary face makes a different refuge admissible. This
replay supplies the original selected programmes as untrusted proposals and
checks identical static collision clouds. It is not a physical flight.

There are **19 new passing tests** for scan identity, age, normal/tangent motion,
mixed faces, nearby walls, stale evidence, free rays, dropout semantics, inherited
risks, motion latches, startup and witness validation.

Final full suite: **600 passed, 1 failed in 78.54 seconds**. The remaining failure
is the unchanged historical acceptance test for the frozen rejected geometry
prototype, `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`.
Its old `GeometryBackgroundShield` still fails step 12. The new profiles' startup
tests pass. No failing test was hidden, skipped or marked expected.

## Scan validation

Each cohort has 1,920 correlated scans: four seeds, two zones, and paired static
and occupied scenes. Actor counts below are matched risk-warning scans in the
four middle-room positive sequences, out of 480. Matching uses actor truth only
in the evaluator. These counts do not measure precision or mission success.

| Profile / seeds | Static false holds, baseline → candidate | After warmup | Actor warnings, baseline → candidate | Persistent static scans | Overall |
|---|---:|---:|---:|---:|---|
| v16 / 36009000000–003 development | 101 → 53 | 60 → 15 | 443 → 443 | 0 | Pass |
| v16 / 41009000000–003 fresh | 72 → 44 | 38 → 14 | 412 → 408 | 0 | Fail: lost warnings |
| strict v16b / 41009000000–003 development | 72 → 72 | 38 → 38 | 412 → 412 | 0 | Fail: no false-hold reduction |
| strict v16b / 42009000000–003 fresh | 85 → 79 | 56 → 50 | 454 → 454 | 1 | Fail: persistent static hypothesis |

False hold means refusal of a zero-control programme where the measured static
cloud alone permits it. Persistent means a visible provisional hypothesis with
an observation span of at least 1.5 seconds. The fresh strict failure occurs at
scan 71 of seed 42009000001, middle-room static control. Neither strict cohort
loses baseline actor-warning coverage or delays its first matched warning.
There are no confirmed-motion or raw-hazard warnings in the static controls.

The strict fresh false-hold reduction is **7.1%**. It is a small improvement with
preserved measured warning coverage, not an overall acceptance pass. Seeds
41009000000–003 became development data after the v16 failure. The strict
candidate was frozen before seeds 42009000000–003 were run.

## Executed flight diagnostics

Every run stops at its first uncertified admission. There are no collisions,
but no completed search-and-return mission and no qualifying close encounter.
All runs use one reset; there is no teleport or mid-mission reset.

| Profile / backend | Seed / beacon | Steps | Completed rooms | Minimum body clearance | Outcome |
|---|---|---:|---:|---:|---|
| rejected v16 / CPU | 34010000000 / absent | 53 | 1 | 0.995 m | Uncertified admission |
| strict v16b / CPU | 34010000000 / absent | 16 | 0 | 0.995 m | Uncertified admission |
| strict v16b / native Gazebo | 34010001000 / present | 24 | 1 | 0.980 m | Uncertified admission |

The previous selected patch candidate stopped at step 12 in both backends. The
longer rejected v16 flight does not outweigh its warning regression. The strict
variant's remaining refusal involves newly visible compact/mixed surface
hypotheses; startup replay success does not generalize to a complete mission.

Strict CPU planner+guard median/p95/max times are **94.2/152.5/180.6 ms**;
7 of 16 cycles exceed the 100 ms deadline. Native times are **30.0/123.9/175.8 ms**;
3 of 24 cycles exceed it. Both strict flights ran after benchmark and pytest
workers finished, and sequentially. The deadline gate fails; these short runs
are not sustained throughput or real-time guarantees.

## Remaining work

The useful next controller experiment is a **certified observation pause before
approaching newly detected compact surfaces**, using further measured views to
separate wall faces from potential occupants. It must start while a valid
hold/refuge is still available and remain subject to the independent guard.
It should be compared against continuous approach on new seeds. This has not
been implemented here. Removing visible-object risk to improve progress proved
unsafe by the experiment's own warning gate.

Admission failures and control-budget overruns must be resolved before full
mission qualification. Additional PPO training alone does not establish missing
surface evidence or repair a guard that retires visible risks. No relaxed safety
threshold, geometry change or actor-speed reduction was used to obtain these
results.

## Evidence and preservation

Candidate manifests freeze 240 inputs for v16 and 252 for strict v16b. The prior
196-input provisional candidate, 229-input background candidate, all 1,144 prior
background evidence files and 135 frozen release inputs are verified unchanged.
The model SHA-256 remains
`9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.
The existing 6,715 installed immutable artifacts verified before archival.
Application preservation checks verify exact backups and report no unexpected
changes. The default and prior static-room 20/20 qualification are unchanged.
These are preservation results, not qualification of either new profile.

Primary evidence:

- `results/room-faces/development-audit.json`, raw CPU/Gazebo mission records,
  startup replays and `coverage-diagnostic.json`.
- `experiments/room_faces_perception_{1,validation_1}` and
  `experiments/room_faces_strict_perception_{1,validation_1}`.
- `experiments/room_faces{,_strict}_development_1/candidate.json`, source snapshots
  and test logs.
- `experiments/room_faces_development_1/evidence.json`, the sealed evidence hashes.

## Reproduce

From `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, use empty output
directories. Failed acceptance/mission commands intentionally return nonzero.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/replay_room_faces_strict.py --output /tmp/strict-face-replay.json
.venv/bin/python scripts/benchmark_room_faces_strict.py --seed 42009000000 --output /tmp/strict-face-scans
.venv/bin/python scripts/room_faces_strict_mission.py --profile v16b --seed 34010000000 --beacon absent --stop-on-safety-failure --output /tmp/strict-face-cpu
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=strict_face_native_reproduction
.venv/bin/python scripts/room_faces_strict_mission.py --profile v16b --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output /tmp/strict-face-native
```

Native Gazebo requires local IPC access. These commands use the existing local
CPU environment and do not require paid services.
