# Reliability follow-up: bound OpenMP worker teams

This is isolated research beside the frozen EchoRescue repository. The running
100-mission baseline is unchanged. No extra live flight workload, compiler or
performance benchmark runs while its reliability lock is held.

## Verified finding

The existing environment sets `OMP_NUM_THREADS=1`, but that is not a hard ceiling
for explicit OpenMP teams. The installed PCL 1.15 normal-estimation implementation
uses `omp_get_num_procs()` and an explicit `num_threads(threads_)` clause:
`/usr/include/pcl-1.15/pcl/features/impl/normal_3d_omp.hpp`, lines 48–80.
The live ICP binary links that implementation and libgomp. A read-only sample
observed 92 total threads; most were not continuously active, so the thread count
alone does not prove saturation.

`probe.py` reproduced an explicit eight-worker team under the current policy and
one worker under `OMP_THREAD_LIMIT=1`. `probe-results.json` preserves both results.
This is library configuration proof, not proof that flight reliability improves.
The candidate also sets `OMP_WAIT_POLICY=PASSIVE` to avoid active worker waiting.
The RTAB-Map maintainer documents an OpenMP waiting-policy issue in
[this upstream report](https://github.com/introlab/rtabmap_ros/issues/1167).

An attempted environment-only OpenCV cap did not constrain the system library in
the initial probe. That failed check is preserved in `initial-opencv-check.json`;
OpenCV/TBB and DDS are not claimed to be bounded by this candidate. OpenCV's
thread control is separately implemented in its
[4.10 source](https://github.com/opencv/opencv/blob/4.10.0/modules/core/src/parallel.cpp).

## Failure diagnosis

`analysis.md` and `analysis-results.json` correlate completed failed attempts with
watchdog interventions, ICP computation time, inlier ratio, and wall-time gaps.
Most ICP computations near the observed interventions take tens of milliseconds,
while intervals between outputs around LAND exceed the wall freshness budget.
This supports investigating scheduling/delivery pauses; it does not establish
which upstream component accounts for the entire pause.

## Queued comparison

`after_campaign.py` waits for the baseline's lock. It refuses to proceed unless
all 100 baseline attempts completed, no unresolved safety halt was recorded, and
the original source hashes still match. Its first active step compiles the PCL
normal-estimation control in `normals_probe.cpp`. Both policies must produce the
same valid/null masks and agree numerically within 1e-5 on 1,728 points across
three noisy surfaces. A failed check stops before any new flight.

Then it runs six **development replays** of the already exposed first failed
layout in this predeclared order:

1. Current policy
2. Bounded OpenMP policy
3. Bounded OpenMP policy
4. Current policy
5. Current policy
6. Bounded OpenMP policy

The order is balanced, not randomized; three repetitions per policy and one
layout cannot establish general reliability. Runtime source, physics, sensor
rates, arming checks and acceptance thresholds remain identical. Each replay
keeps its full original result, contact measurement, source-age timeline and
camera evidence. A safety fault stops the follow-up.

Results will be saved under
`/home/oles/projects/ECHORESCUE/projects/reliability/campaigns/thread-budget-development-v1/`.
They are not added to the original 100 or presented as fresh holdout evidence.
There is no automatic promotion and no automatic new 100-mission claim. A
reviewed repair needs fresh evaluation worlds after these development trials.

`status.json` is the current follow-up phase. `plan.json` records the prepared
order, candidate environment, prerequisites and source hashes. The queued job's
console is `/tmp/echorescue-thread-budget-followup.log`.
