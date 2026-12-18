# Multi-area mission results — 29 November 2026

Three assigned destination-side areas, synthetic single beacon; not whole-building coverage.

The frozen PPO/controller and original single-area mission are unchanged. The new opt-in executive searches the original assigned destination, then two areas offset 1.5 m to either side, before returning home. Each area requires measured arrival and 20 search ticks. Three distinct fresh packets are required per area; partial observations cannot combine across areas. Confirmed detections remain recorded while later areas are searched. Search continues through all three areas, even after a detection.

One plant reset is permitted at the beginning. The map, actors and sensor clocks continue across all goals. Each leg has a bounded timeout; incomplete coverage aborts to home and fails the mission, even if the drone returns and settles. The existing independent collision/sensor safety controller remains active. Home braking/hold and command auditing use the previous limits.

| Case | Seed | Beacon | Pass | Areas | Collisions | Home error | Sim seconds |
|---|---:|---|---|---:|---:|---:|---:|
| destination-doorway | 25010000000 | present | True | 3 | 0 | 0.0442 m | 69.0 |
| destination-doorway | 25010000000 | absent | True | 3 | 0 | 0.0442 m | 69.0 |
| destination-doorway | 25010000001 | present | True | 3 | 0 | 0.0224 m | 93.2 |
| destination-doorway | 25010000001 | absent | True | 3 | 0 | 0.0224 m | 93.2 |
| destination-outage | 25010000000 | present | True | 3 | 0 | 0.0336 m | 44.9 |
| destination-outage | 25010000000 | absent | True | 3 | 0 | 0.0336 m | 44.9 |
| destination-outage | 25010000001 | present | True | 3 | 0 | 0.0278 m | 48.3 |
| destination-outage | 25010000001 | absent | True | 3 | 0 | 0.0278 m | 48.3 |
| destination-native-doorway | 25010000000 | present | True | 3 | 0 | 0.0328 m | 93.9 |
| destination-native-doorway | 25010000000 | absent | True | 3 | 0 | 0.0220 m | 74.8 |
| dashboard-cpu | 25000000000 | present | True | 3 | 0 | 0.0410 m | 65.9 |
| dashboard-native | 25000000000 | present | True | 3 | 0 | 0.0316 m | 95.0 |

These are initial smoke evaluations, not a replacement for the original 640 navigation / 32 single-area mission qualification results. The new mode is experimental. Native timing can vary with software rendering.

Development history: straight-line intermediate search points were unsuitable inside moving-obstacle traffic. At least two initial doorway episodes safely timed out and returned without completing coverage. A later offset transit-area attempt also failed to resolve navigation reliably; superseded workers were interrupted and their telemetry retained. All development outputs remain under results/multi-area; only the destination-* directories are counted above. No failed records were deleted or relabelled.

The task uses three assigned inspection sites in the destination room of existing scenes. It does not implement autonomous room discovery, volumetric coverage, real survivor recognition, battery certification, or aircraft deployment. Areas are task inputs; the controller still receives sensor-derived observations rather than obstacle truth. No retraining was needed for this mission-level extension.

## Reproduce

From the lab directory:

```bash
PYTHONPATH=$PWD .venv/bin/python -m pytest -q
PYTHONPATH=$PWD .venv/bin/python scripts/multi_area_mission.py --profile v6 --family doorway --seed 25010000000 --count 2 --beacon both --output results/my-multi-doorway
PYTHONPATH=$PWD .venv/bin/python scripts/multi_area_mission.py --profile near --family crossing_loss --seed 25010000000 --count 2 --beacon both --output results/my-multi-outage
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=echorescue_multi_area_reproduction
.venv/bin/python scripts/multi_area_mission.py --profile v6 --family doorway --seed 25010000000 --beacon both --backend native --output results/my-native-multi
```

Use a fresh output directory, or --resume with the exact saved identity. Resume restarts only uncompleted episodes; it does not resume a partial physical flight. Keep native runs on distinct Gazebo partitions.

From the EchoRescue application root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --multi-area --backend native --gazebo-window
```

In the dashboard check “Search three areas before returning”; choose Native Gazebo and “Open live Gazebo window” to view. The dashboard reports areas searched. Close Gazebo view after completion to release the job. Leaving the checkbox clear retains the original qualified single-area mode.

Quality checks: 785 application tests passed, 2 skipped; 130 navigation tests passed; 64 application source files passed uncached type checking; compilation passed. Quality logs and source hashes are saved with the results. Regenerate the numerical table with `PYTHONPATH=$PWD .venv/bin/python scripts/report_multi_area.py`.

Next: validate this experimental mode on a larger fixed held-out seed set before expanding to room discovery.
