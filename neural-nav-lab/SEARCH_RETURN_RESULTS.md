# Assigned-zone search and return — actual evaluation

Verdict: **passed_assigned_zone_mission_gates**. The immutable navigation controller and PPO weights are unchanged.

| Backend | Scene | Complete missions | Correct search | Returned | Settled | Collisions | Audits |
|---|---|---:|---:|---:|---:|---:|---:|
| cpu | doorway | 8/8 | 8 | 8 | 8 | 0 | 8 |
| cpu | double_crossing | 8/8 | 8 | 8 | 8 | 0 | 8 |
| cpu | crossing_loss | 8/8 | 8 | 8 | 8 | 0 | 8 |
| native | doorway | 4/4 | 4 | 4 | 4 | 0 | 4 |
| native | crossing_loss | 4/4 | 4 | 4 | 4 | 0 | 4 |

24 CPU missions use 12 unique scene configurations with positive/negative pairs; 8 native missions use 4 distinct configurations with positive/negative pairs. Pairs are not independent scene draws. Native timing/trajectories can differ. All accepted results are retained without retries.

Maximum true-home error: 0.060 m. Maximum hold drift: 0.124 m. Maximum final hold speed: 0.025 m/s. Every trace is checked for monotonic step continuity and one observed reset.

## Mission behavior and development history

The executive uses measured position for leg arrival and records measured home once. Outbound travel, search, return, braking and continuous hold share one plant, map and sensor clock. The synthetic distress sensor has bounded range/visibility and reception noise. Three distinct fresh packets confirm the signal; an absent beacon is recorded as not found. Beacon packets do not steer the drone.

Early development caught premature hold measurement and safety-driven motion during hold. The executive now waits for an uninterrupted stable hold within a fixed deadline. One candidate/cohort was withdrawn after review found it consumed evaluator arrival; all partial data and source are retained under protocol 1. Protocol 2 uses fresh seeds and measured arrival. No qualification result from protocol 1 is counted.


## Scope and stopping point

This is a bounded assigned-zone synthetic-beacon workflow, not autonomous building coverage, human recognition, realistic acoustic propagation, battery/reserve qualification, ArduPilot guidance or aircraft validation. See [fixed protocol](SEARCH_RETURN_PROTOCOL_2.md) and `experiments/search_return_2/evidence` for every result and identity.

The declared mission gates passed. Use this frozen bounded workflow; further model training is not required for this scope.

![Actual mission evaluation](results/search-return-evaluation.png)

## Application acceptance and commands

The final measured-arrival executive also passed three separate application runs: beacon-present CPU, beacon-absent CPU, and beacon-absent native Gazebo. All returned, settled, reported the correct search result, used one reset, avoided collision and passed command audits. These are demonstrations on development scenes and are not added to the fresh 32-mission cohort.

Full application regression: **763 passed, 2 skipped**. Installed navigation/mission suite: **121 passed**. Final application/dashboard boundary suite: **36 passed**. Mission state/sensor/truth-boundary tests: **9 passed**. Exact logs, identities and application mission traces are in `experiments/search_return_2/application_acceptance`.

From `/home/oles/projects/ECHORESCUE`:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --beacon absent
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --backend native
```

The dashboard at http://127.0.0.1:8000/neural-navigation displays mission phase, beacon finding, return/settle result and measured route history. Native mission execution runs headlessly and updates this page; the separate `neural watch` command remains a one-way Gazebo viewer.

Reproduce the fresh cohort from the lab, using a new output directory:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/search_return_mission.py --profile v6 --family doorway --seed 25040000000 --count 4 --beacon both --output runs/reproduction/search_return_cpu_doorway
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH" GZ_PARTITION=echorescue_search_return_reproduction
.venv/bin/python scripts/search_return_mission.py --backend native --profile v6 --family doorway --seed 25050000000 --count 2 --beacon both --output runs/reproduction/search_return_native_doorway
```

Other exact profile/family identities are in `experiments/search_return_2/protocol.json`. `--resume` requires the same identity and skips completed rows. The original one-way release archive and qualified model are unchanged. No training or paid services were used for this mission extension.

## Handoff artifact

`releases/echorescue-search-return-addon-1.tar.gz` bundles this executive, protocols, source snapshots, application overlay, actual results and retained development/withdrawal evidence. It requires the separately retained Simulation Release 1.0 base and its recorded dependencies. Verify its `.sha256` file from inside `releases`. The manifest is embedded, and extraction hashes are checked during packaging. The guarded application installer expects the recorded original-file baseline; the archive is a review/handoff artifact, not a universal installer for arbitrary application versions.

![Completed native mission and return route in EchoRescue](results/search-return-application-view.png)
