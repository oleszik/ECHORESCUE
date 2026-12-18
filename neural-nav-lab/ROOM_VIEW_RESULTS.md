# Certified viewpoint selection — 4 December 2026

**Development only; rejected as a replacement.** Viewpoint selection is
implemented and executes independently certified moves. Results are mixed: a
native run lasts longer, but the previously longer CPU case regresses and no
complete mission passes. The existing default, guard margins and PPO weights
remain unchanged.

## Implementation

The planner retains the accelerated independent guard and bounded observation
pause. For ambiguous measured hypotheses it ranks at most 675 nearby, observed
candidate endpoints using the existing refuge-reserve model. It synthesizes at
most ten additional 18-control programmes. Every programme has a six-control
braking suffix. All trajectory checks, including fallback and revalidation,
remain within the existing 88-programme budget.

With a measured refuge available, a candidate moves toward another viewpoint
then targets that actual refuge as its return backup. Without one, it must meet
the unchanged 1.0 m new-refuge reserve. Timed clearance, velocity, observed-space
and early-retreat checks still apply. The selected programme is untrusted input
to the independent guard, which recomputes its certificate.

Viewpoints use predicted angular parallax to measured hypothesis centres as an
information surrogate; it does not establish that a hidden face will be seen.
New proposals require at least 0.08 m predicted excursion and 0.02 rad parallax.
There are no simulator labels, actor trajectories or evaluator boxes in this
selection. An episode lasts at most 1.8 s, remembers 64 recent regions and shifts
its remaining programme with elapsed time. Each continuation is revalidated;
if it fails, normal planning resumes rather than forcing the excursion.

Trace records distinguish proposed and actually selected view programmes.
Independent audit checks the executed certificate, geometric witness, measured
anchor history, return error, refuge reserve, duration and bounded region cache.
Original goal/coverage/search/return and body-clearance gates are unchanged.

## Admission diagnosis

The old finite library mostly offers a long advance or a one-step braking pulse
when no anchor exists. On saved measured inputs at the old step-2 failure for
seed 47010000000, an offline search of 1,152 planar pulse programmes finds **39**
that satisfy the same measured-model admission conditions. This demonstrates a
library coverage gap. It omits the planner's observed-space mask and is not a
physical test or proof of a fully observed path. The live controller does check
observed space and independently executes its selected proposals.

A separate diagnostic covers the reachable XY region with a grid and a
1-Lipschitz cell-radius allowance. It evaluates an optimistic final-time bound:
static points, raw hazards, vertical constraints and path constraints are omitted.
The detection-loss model and measured velocity/command limits remain. A bound
below the required reserve proves infeasibility for that measured-model state;
a higher bound is inconclusive. Four tests cover this calculation, including
zero reachable extent.

For fresh seed **48010000000 at step 10**, both baseline and candidate have no
recorded refuge. The optimistic upper bound is **0.85417 m**, including the grid
cover allowance, below the required **1.0 m** new-refuge reserve. Thus no planner
can satisfy the current admission rules from that state. This does not prove
the physical room is unsafe, nor authorize reducing a margin or inventing an
anchor. Other sampled failures remain inconclusive under this bound.

An evaluator-only leave-one-risk-out analysis identifies the contributors:

| Hypothesis removed in offline analysis only | New-refuge optimistic upper bound | Admissible sampled programmes |
|---|---:|---:|
| None | 0.854 m | 0 |
| Current hypothesis near `[0.766, 8.540, 1.858]` | 2.018 m | 52 |
| Current hypothesis near `[0.743, 1.211, 1.853]` | 0.854 m | 0 |
| Retained hypothesis near `[3.141, 1.365, 2.233]` | 1.176 m | 513 |

**No risk was removed from any flight.** This attribution locates the sensor
evidence/association problem; it does not justify calling either object static.
The earlier experiments already demonstrated that unsafe background retirement
can lose moving-occupant warnings.

## Executed comparisons

All runs stop on the first uncertified admission, use one reset and have zero
collisions. No run completes full search, return and settled home hold or a
qualifying close moving-occupant encounter.

| Backend / seed / beacon | Baseline steps | Viewpoint steps | Candidate completed rooms | Independently selected view cycles |
|---|---:|---:|---:|---:|
| CPU development / 47010000000 / absent | 2 | 4 | 0 | 1 |
| CPU development / 47010000001 / present | 2 | 3 | 0 | 2 |
| CPU development / 44010000000 / absent | 152 | 53 | 1 | 19 |
| CPU fresh / 48010000000 / absent | 10 | 10 | 0 | 0 |
| CPU fresh / 48010000001 / present | 1 | 2 | 0 | 1 |
| Native Gazebo development / 34010001000 / present | 7 | 81 | 1 | 2 |

The 152→53 CPU result is a regression and prevents promotion. The 7→81 native
result is one diagnostic pair with different measured input histories, not proof
of general improvement. A longer run alone is not mission success. Minimum body
clearance across the final candidate runs is 0.915 m; native minimum is 0.980 m.
Every executed-view witness check passes, but overall task/admission gates fail.

The original CPU baseline was reproduced through a capture mode that changes
only diagnostic logging. A complete functional-data digest for seed 47010000000
matches the preceding archived v18 run after explicit timing/identity/logging
fields are excluded. The candidate was frozen before fresh seeds 48010000000–001
were executed. Two earlier development prototypes, their failed runs and exact
source identities remain archived; they are not substituted for final results.

## Compute and tests

Final candidate planner-plus-guard measurements:

| Run | Median | p95 | Cycles exceeding 100 ms |
|---|---:|---:|---:|
| CPU development 47010000000 | 43.7 ms | 59.1 ms | 0/4 |
| CPU development 47010000001 | 77.9 ms | 96.6 ms | 0/3 |
| CPU development 44010000000 | 65.5 ms | 136.4 ms | 7/53 |
| CPU fresh 48010000000 | 45.3 ms | 106.3 ms | 1/10 |
| CPU fresh 48010000001 | 49.7 ms | 62.9 ms | 0/2 |
| Native Gazebo | 70.5 ms | 124.3 ms | 13/81 |

Candidate timing runs are sequential and precede the full test suite; two
supplementary baseline captures were repeated afterward. Samples are short and
unequal; the deadline gate still fails where overruns occur. Endpoint-grid
ranking is additional bounded compute, not a relaxation of the compute gate.
Offline broad searches and feasibility calculations are excluded from control
timings and never run inside the controller.

Seven new planner/witness tests and four feasibility-bound tests pass. Final full
suite: **627 passed, 1 failed**. The unchanged historical rejected geometry
prototype still fails
`tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`.
No old test or prototype was changed to conceal that failure.

## Preservation and evidence

The policy freezes **285 inputs** before fresh validation. All 277 parent inputs,
628 preceding accelerator evidence files and 135 frozen release inputs remain
verified. The four offline bound tests/helpers are separately sealed. The 8,846
previously installed immutable artifacts verified before archival. Original
application backups/default and prior static-room 20/20 qualification remain.
These preservation results do not qualify this candidate.

PPO weights remain
`9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.
No AI weights were trained. The risk forecast, tracking, sensor models, unknown
motion bounds, physical geometry and actor speeds were not changed.

Primary evidence: `results/room-view/development-audit.json`, raw mission
directories, baseline-capture equivalence, coarse/refined feasibility diagnosis,
risk ablations, and `experiments/room_view_development_1` with frozen sources,
test logs and the sealed `evidence.json`.

## Next useful work

Validate the construction and temporal association of the two identified risk
hypotheses on saved sensor traces, with independent moving-occupant negative
controls. Add a preflight admissibility check so an uncertifiable initial state
is reported explicitly. Keep failed held-out missions failed; changing a score
or adding more PPO training cannot repair a state with no admissible refuge.
Any change to risk assumptions or launch conditions requires a separate declared
protocol and revalidation, not silent adjustment to make the benchmark pass.

## Reproduce

From `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, use empty output
directories. Failed mission/full-suite commands intentionally return nonzero.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/room_view_mission.py --baseline-capture --seed 47010000000 --beacon absent --stop-on-safety-failure --output /tmp/view-baseline
.venv/bin/python scripts/room_view_mission.py --seed 47010000000 --beacon absent --stop-on-safety-failure --output /tmp/view-candidate
.venv/bin/python scripts/diagnose_room_view.py /tmp/view-baseline --output /tmp/view-pulse-diagnosis.json
.venv/bin/python scripts/analyze_view_feasibility.py /tmp/view-baseline /tmp/view-candidate --refine --output /tmp/view-feasibility.json
# Fresh pairs: seeds 48010000000/absent and 48010000001/present.
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=viewpoint_native_reproduction
.venv/bin/python scripts/room_view_mission.py --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output /tmp/view-native
```

Native Gazebo requires local IPC access. All work uses local CPU resources and
the existing compiled accelerator. No paid services are required.
