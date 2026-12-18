# Frozen campaign: timing diagnosis

Snapshot: 14 completed attempts, 8 successes, 6 failures. The full 100-mission campaign is not complete.

| Failed case | Watchdog requests | Previous ICP compute | Gap across LAND | Previous inlier ratio |
|---|---:|---:|---:|---:|
| evaluation-001 | 1 | 0.101616 s | 1.1861162185668945 s | 0.540364 |
| evaluation-002 | 1 | 0.03518 s | 1.554429292678833 s | 0.574003 |
| evaluation-003 | 1 | 0.035067 s | 1.7572131156921387 s | 0.569213 |
| evaluation-005 | 1 | 0.051419 s | 0.9307975769042969 s | 0.60836 |
| evaluation-011 | 1 | 0.072394 s | 1.0621707439422607 s | 0.622897 |
| evaluation-014 | 0 | None s | None s | None |

The compute durations are reported by ICP itself; the gaps are wall-time differences between log outputs. This narrows the investigation toward delivery/scheduling pauses, but does not identify the entire raw-lidar-to-controller delay chain.

A live read-only sample observed 92 odometry threads on the 8-vCPU VM. During a 3-second sample, 23 threads accumulated CPU time, totalling 1.29 CPU seconds. Most threads were not continuously active: thread count alone is not proof of CPU saturation. CPU pressure reported roughly 18% waiting during that observation; memory pressure was zero.

Installed PCL 1.15 normal-estimation headers explicitly request omp_get_num_procs() threads when no explicit estimator count is provided, and use num_threads(threads_) on the parallel region. The current OMP_NUM_THREADS=1 therefore is not a hard ceiling. The library probe reproduces an eight-thread explicit team and verifies OMP_THREAD_LIMIT=1 reduces it to one.

The proposed profile additionally uses passive OpenMP waiting. No safety limits, scan rates, registration thresholds, image evidence thresholds or physics settings are changed. OpenCV/TBB remain separately threaded; an environment-only OpenCV cap was not effective in the initial system-library probe and is not claimed as a fix.

No flight improvement is established yet. Compilation, normal-estimation equivalence checks and six development replays are queued after the complete baseline releases its lock. A baseline safety halt, source drift, failed numerical check or replay safety fault stops that follow-up.
