# V7 stop/start and occluded moving obstacles

**Status: passed the predeclared V7 gates.** The selected model reached 900/900 CPU goals and 90/90 native Gazebo goals, with zero collisions. Minimum measured native clearance was 0.400 m. Static CPU regression: 99/100 with one timeout; V6 moving CPU regression: 100/100; all 65 tests passed. See [actual results](STRESS_V7_RESULTS.md). Original V3–V6 models and the application remain preserved.

Three scenario families separate stop/start motion, physical occlusion and their combination. Scheduled actors follow finite seeded waypoint schedules with cubic easing, randomized dwell times, later targets and speeds; there is no repeating sine period for these actors. Position and velocity are continuous, nominal peak speed is bounded at 0.55 m/s; native feedback commands remain capped at 0.8 m/s, and the first stop/restart occurs during a normal flight. The occluded-crossing control retains a continuously moving actor.

A solid full-height screen blocks the initial view of occluded actors. Occlusion comes from the same physical geometry used for LiDAR and collision tests. Every nominal0.75m/s direct flight intersects the actor trajectory. Screens, start/goal headings and scenes rotate by quarter turns; start/goal altitude and sensor heading vary. Body dimensions, room size, speed caps, V6 sensing faults and the independent safety controller are preserved.

Truth-based audits measure visible samples on the actor's nearest face through the static geometry, actual stop samples, and actual restart samples. Native audits use the actor's measured odometry velocity. These metrics are evaluator-only; they are never supplied to the policy, map or safety controller. Visibility is a geometric face-sampling metric, not a count of noisy accepted LiDAR beams.

Three PPO seeds each add32,768 transitions to the selected V6 policy (294,912→327,680), using four workers. Curriculum: stop/start, then occlusion, then both, then a random mixture. Atomic checkpoints retain model/optimizer state and curriculum progress. Configuration and source hashes prevent incompatible resumption. The original V6 policy is a fourth development candidate; new weights are not assumed to be better.

The protocol is `runs/stress_v7/protocol.json`. Development:90 routes/candidate, seeds10030000000–10030000029 across three families. Static CPU regression: 100 routes, seeds3000007000–3000007019. V6 moving CPU regression: 100 routes, seeds11200000000–11200000024 across four families. Final CPU:900 routes, seeds11000000000–11000000299 per family. Native:90 flights, seeds11100000000–11100000029 per family.

Gates retain zero collisions and at least0.10m measured moving-body clearance. CPU requires≥855/900 goals and≥270/300 per family. Native requires≥86/90 and≥27/30 per family, actor path error≤0.15m, actual displacement≥0.5m, and arrival settling≤0.3m/0.2m/s. Occluded trials must start at≤25% geometric visibility and later reach≥50%. Scheduled trials must contain at least three measured stop and restart samples each. Weights and control source freeze before final cohorts.

Initial development: preserved V6 reached30/30 CPU goals with no collisions; all 65 automated tests passed. These are not final qualification results. Original application files and V3–V6 bundles remain unchanged.

## Commands

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/train_stress.py --seed 0
.venv/bin/python scripts/train_stress.py --seed 1
.venv/bin/python scripts/train_stress.py --seed 2
.venv/bin/python scripts/eval_stress.py --model models/planner_ppo_v6_measured/model.zip \
  --count 10 --seed 10010000000 --out runs/stress_v7/v6_baseline_dev.json
GZ_PARTITION=echorescue_v7_pilot .venv/bin/python scripts/physical_stress.py \
  --root runs/stress_v7/native_pilot --count 1 --resume
```

All computation stays in the local CPU VM. TensorBoard remains at http://127.0.0.1:6006/ and includes `runs/stress_v7/seed*/tensorboard`.

Limitations: compact scripted actors, axis-aligned screens, bounded localization and no heading-estimation error. This phase does not establish arbitrary human behavior, crowds, realistic acoustics, real flight or multiple-drone safety.


## Qualified runtime and complete qualification

```bash
.venv/bin/python scripts/stress_campaign.py
.venv/bin/python scripts/monitor_stress.py
.venv/bin/python scripts/validate_stress_cohort.py
.venv/bin/python scripts/report_stress.py
.venv/bin/python -m echorescue_nav.stress_model --family occluded_stop_start
GZ_PARTITION=echorescue_v7_live QT_QPA_PLATFORM=xcb \
  .venv/bin/python scripts/gazebo_stress_live.py --family occluded_stop_start
```

Frozen artifact: `models/planner_ppo_v7/`, including 25 source snapshots, both full qualification cohorts, regressions and protocol. Source/model mismatches stop loading or resumed evaluation. To rerun evaluation independently, use a fresh output path with `scripts/eval_stress.py --model models/planner_ppo_v7/model.zip --count 300 --seed 11000000000 --out /tmp/v7-cpu-repro.json`; use `scripts/physical_stress.py --model models/planner_ppo_v7/model.zip --count 30 --seed 11100000000 --root /tmp/v7-native-repro --resume` in an isolated GZ_PARTITION for all 90 native cases. Gazebo scheduling is not bit-exact.
