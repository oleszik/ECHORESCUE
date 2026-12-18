# Three-area held-out validation — 29 November 2026

This evaluates the unchanged three-area candidate on seeds fixed before execution. It does not tune or retrain the controller. The complete predeclared cohort is 32 CPU missions and 8 native Gazebo missions, paired beacon present/absent. These are 16 distinct CPU scene configurations and 4 distinct native scene configurations; paired outcomes are not independent statistical trials. Native seeds are separate from CPU seeds.

Scope: Three assigned destination-side areas, synthetic single beacon; not whole-building coverage.

Recorded: **40 / 40**; successful: **40**; collisions: **0**. Complete: **True**; promotion gates passed: **True**.

All gates require complete unique accounting, 100% successful missions, zero collisions, independently recomputed command audits, one initial reset, and three ordered search completions before return. No failed episode is retried, replaced or deleted. A safe return after abort is recorded as a failed mission.

| Backend | Scene | Passed / recorded | Collisions | Maximum home error |
|---|---|---:|---:|---:|
| cpu | doorway | 16 / 16 | 0 | 0.0483 m |
| cpu | crossing_loss | 16 / 16 | 0 | 0.0452 m |
| native | doorway | 4 / 4 | 0 | 0.0386 m |
| native | crossing_loss | 4 / 4 | 0 | 0.0378 m |

## Failed missions

No recorded failures.

## Decision

The candidate passed this bounded cohort. The application enables it as the default for doorway and crossing-with-LiDAR-outage only when the installed protocol/verdict hashes and candidate source hashes verify. Missing, incomplete or altered evidence retains the original default. `--single-area` or clearing the dashboard checkbox selects the original mission; other scenarios retain their previous default. Whole-building coverage, room discovery, hardware flight and real survivor recognition remain outside scope.

## Reproduce

From the lab root:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/multi_area_holdout.py --run
PYTHONPATH=$PWD .venv/bin/python scripts/multi_area_holdout.py --report
PYTHONPATH=$PWD .venv/bin/python scripts/report_multi_area_holdout.py
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
```

The first command verifies the source/model fingerprints, creates the fixed protocol only if absent, launches four CPU shards and two native workers on separate Gazebo partitions, and resumes only episodes without a saved result. Recorded failures are skipped on resumption, never retried. Native Gazebo requires the local ROS 2 installation at `/opt/ros/lyrical`; the launcher sources it automatically. All work runs locally. Each job stores its exact command, log, exit code, scene metadata, complete results, command traces and telemetry. The validator leaves the frozen controller and model unchanged. The application default is updated separately after the complete cohort passes.

CPU seeds: 27011000000–27011000007 in both scene families. Native seeds: 27011001000–27011001001 in both scene families. All use both beacon settings.

Evidence: [protocol](experiments/multi_area_holdout_1/protocol.json), [verdict and all episode summaries](experiments/multi_area_holdout_1/verdict.json), and per-job raw `mission-results.json` files under that directory. Source hashes and validator tests are in `validation-tools.json`.

Limits: three assigned inspection points in the destination room, with bounded dwell and a simplified synthetic beacon. The model does not infer unexplored rooms or prove area/volume coverage. Qualification of the original one-way controller and single-area mission is unchanged. Application integration was updated to select the validated default only for the two tested scenarios, with explicit single-area rollback. Validation: 794 full application tests passed, 2 skipped; 40 final routing/integrity integration tests passed; 138 navigation tests passed; 64 source files passed uncached type checking; compilation passed. The extra final integration checks include three new CLI routing cases added after the full suite. The frozen flight controller, PPO model and original single-area mission are unchanged.

Next: add room-level exploration and coverage accounting as a separate capability; more repeats of these two scene families are not needed before using this bounded mode.
