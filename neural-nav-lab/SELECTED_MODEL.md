# Selected navigation model

Superseded for detour navigation by [planner-assisted PPO v3](PLANNER_V3_RESULTS.md). This report retains the previous sparse-scene baseline.

**CPU acceptance passed.** The selected system is a frozen PPO LiDAR policy plus a denser LiDAR safety scan and predictive command filter. The neural weights alone do not deliver the reported result.

## Fresh CPU qualification

Before evaluation, the gate was fixed at at least 90% goal success and at most 2% observed collisions at each level 0–2, on 200 new scenes per level. The final conservative candidate used seeds 70000–70199, separate from development seeds 21000–21199. It was selected from development results, then frozen before this final test.

| Difficulty | Goals / 200 | Collisions / 200 | Success |
|---|---:|---:|---:|
| 0 | 196 | 0 | 98.0% |
| 1 | 199 | 0 | 99.5% |
| 2 | 194 | 0 | 97.0% |

Total: 589/600 goals, 0/600 collisions. Observed zero collisions is not a collision-free guarantee. The model card includes Wilson 95% intervals; zero events in 200 trials still admits a nonzero underlying risk.

## Physical Gazebo validation

The same learned weights run with native Gazebo LiDAR/IMU, half-speed commands, a 0.60 m predictive clearance, a 2 m/s² acceleration predictor, and a proportional final approach within 1 m of the goal. The CPU stack uses its original PPO action directly through the predictive shield; the physical adapter is a separate control configuration.

The first direct transfer completed 4/6 routes with two collisions. Slower commands and larger clearance achieved 5/6 with no collisions, but one route stalled 0.57 m from its target. The final-approach controller resolved this in development (6/6). After freezing those changes, the physical pilot used entirely new seeds 32000–32009 at each difficulty.

| Difficulty | Goals / 10 | Collisions / 10 | Timeouts / 10 |
|---|---:|---:|---:|
| 0 | 10 | 0 | 0 |
| 1 | 10 | 0 | 0 |
| 2 | 10 | 0 | 0 |

Physical pilot gate passed: **True**. This is a small transfer study, not a full physical or real-aircraft safety qualification.

## What changed and what was retained

- Selected weights: PPO, LiDAR training seed 2, 262,144 training transitions. `models/selected_cpu_ppo/model.zip` contains the policy and optimizer state; the loader verifies its SHA-256.
- The final CPU safety stack uses an additional 226-ray noisy 3D LiDAR scan, 0.60 m clearance, seven predicted 0.1 s motion steps and local alternative command candidates. Policy inputs remain the original 48 LiDAR rays, target estimate, velocity and IMU. This improvement combines more safety sensing and predictive control; it is not evidence that PPO alone improved.
- The shield reads sensor points and velocity, not obstacle boxes or the goal. The physical final approach uses the already-assumed target/localization estimate. No paid cloud services or real aircraft were used.
- Matched development baseline (same 200 scenes per level): original sparse reactive stack successes 99.5%, 93%, 87%, with collisions 0%, 5.5%, 11.5%. The final dense predictive stack reached 99%, 98.5%, 97%, with zero collisions in that cohort.
- The earlier 0.40 m candidate passed its first 600-scene CPU holdout (98%, 96%, 98%; five total collisions), but an extra 10-scene demo had one collision. Both results are preserved. The more conservative 0.60 m candidate was then selected using development scenes and tested on a new 600-scene holdout. Its extra 10-scene demo completed 10/10 with no collisions.
- All original pilot and nine extended sensor/seed runs are preserved. An optional extra training branch was stopped after its latest complete checkpoint at 466,944 steps because an earlier frozen policy with better safety control met the gate; that later branch was not selected on the final cohort.
- The existing EchoRescue runtime defaults and original tracked source remain unchanged. Qualification is limited to the tested single-drone simulated room distribution, known target localization and levels 0–2. Level 3, harder maps, moving obstacles, richer acoustic propagation and real-flight qualification remain untested.

## Run the selected CPU stack

From this lab directory:

```bash
.venv/bin/python -m echorescue_nav.selected --difficulty 2 --episodes 20 --seed 80000 --out results/selected_new_rollouts.json
.venv/bin/python -m pytest -q
# Reproduce the exact frozen CPU qualification:
.venv/bin/python scripts/search_probe.py --run runs/model-search/candidate_262k_dense_predictive --episodes 200 --seed 70000 --clearance .6 --out results/reproduced_qualification.json
# Reproduce the physical pilot; requires ROS sourcing and local socket permission:
source /opt/ros/lyrical/setup.bash
export GZ_PARTITION=echorescue_neural_search
.venv/bin/python scripts/physical_search.py --root runs/model-search/physical_reproduction --seed 32000 --count 10
```

Keep the physical adapter and simulator worlds together. CPU and Gazebo controllers are distinct configurations; loading only the zip into an arbitrary drone controller does not reproduce these results.

## Evidence

- `models/selected_cpu_ppo/model.json`: model card, thresholds, checksums and confidence intervals.
- `models/selected_cpu_ppo/qualification.json`: all 600 final CPU episode records.
- `runs/model-search/verdict.json`: machine-readable verdict and physical counts.
- `runs/model-search/physical_final/results.json`: all 30 physical traces.
- `results/search-tests.txt`: automated tests, including selected-model checksum checks.
- `runs/model-search/`: preserved failed and successful development experiments.

![Qualification](results/selected-qualification.png)

![Selected CPU trajectory](results/selected-v2-trajectory.png)

## Obstructed-route demonstration and stress-test correction

The earlier live demo had no guaranteed blocker on its start-to-goal segment. It should not be treated as evidence of broad-barrier avoidance. The corrected live scene starts at (1.2,5,1.8), targets (8.5,5,1.8), and places two solid 0.8×1.6×1.6 m blocks directly on that segment. An automated geometry check verifies both intersections and the existence of a feasible detour. Native Gazebo flights completed with approximately 1.65–1.68 m lateral/vertical deviation and no collision in the first two fresh-server runs. These are demonstrations, not an additional randomized qualification cohort.

A separate full-height broad-barrier CPU test timed out safely after 240 steps. The current policy does not reliably route around broad barriers; the earlier qualification is limited to the randomized sparse-box distribution. Raw failure: `results/broad_barrier_failure.json`.

The demo now changes only the GUI's wall/ceiling wireframe rendering through `/gui/view/wireframes`; physical collisions and server-side LiDAR remain unchanged. The camera starts outside the room. Cyan dashes mark the direct route, red blocks obstruct it, the orange drone follows the selected policy, and the green sphere marks the goal. Each replay uses a fresh physics server because resetting pose or world state alone left motor/controller state behind.

Live evidence is under `results/obstructed_demo/`; `results/obstructed-tests.txt` records the 19 passing tests.
