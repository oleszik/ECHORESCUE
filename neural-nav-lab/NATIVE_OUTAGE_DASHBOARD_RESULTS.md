# Native crossing with LiDAR outage — dashboard demonstration, 2026-11-28

**Passed on its first dashboard launch.** Scenario: crossing with LiDAR outage. Backend: native headless Gazebo. Beacon: present. Seed: 25000000000. This is one demonstration using the retained frozen controller, not a new qualification cohort.

The mission confirmed the synthetic distress beacon, returned home and completed the stable hold with zero collisions. All 528 raw commands were independently audited; modality, freshness and recovery checks passed. The trace has continuous step numbering and one reset at startup.

## Actual outage and recovery

LiDAR delivery was scheduled to stop from 2.645 to 7.717 simulation seconds (5.071 s). Maximum control LiDAR age reached **5.40 s**. Across the whole mission, 77 control cycles had LiDAR age above 0.35 s; all 77 used fresh acoustic emergency authority and passed its command-cap/freshness audit. These counts include native delivery-cadence staleness outside the programmed window; they are not 77 separate outages.

At recorded replay frame 22 / step 89, LiDAR age was 5.40 s, the raw safety mode was `acoustic_emergency`, and the normal route was withheld. A normal route is recorded again at step 133. Acoustic sensing and pose remained available; this does not test simultaneous total sensor loss. The dashboard's side panel shows the latest completed state even when the timeline is on an earlier outage frame.

| Actual measure | Result |
|---|---:|
| Collision | No |
| Beacon | Confirmed |
| Return and stable hold | Passed |
| Simulation duration | 52.8 s |
| Wall duration including startup | 60.2 s |
| True-home error | 3.45 cm |
| Maximum hold drift | 12.27 cm |
| Final hold speed | 0.0237 m/s |
| Minimum body clearance | 0.863 m |
| Maximum actor path error | 0.0097 m |

Search began at 27.1 s, return at 29.1 s, home arrival at 46.4 s, stable hold at 50.8 s and completion at 52.8 s. Policy weights and the frozen navigation/mission code are unchanged. No training or code changes were needed.

## Replay and reproduce

The completed native mission remains at http://127.0.0.1:8000/neural-navigation. For the outage frame, turn off Follow latest telemetry and select frame 22; its caption shows step 89 and 5.40 s LiDAR age. Restore Follow latest telemetry to see the completed result.

To repeat through the page, choose Crossing with LiDAR outage, Native Gazebo (headless), Present, seed 25000000000, then Start mission. Equivalent CLI command from the repository root:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m echorescue.cli neural mission --profile near --family crossing_loss --backend native --beacon present --seed 25000000000
```

Native sensor scheduling can change exact paths/timing between executions. [Full summary](results/dashboard-outage-mission-2026-11-28/summary.json), [raw mission and command trace](results/dashboard-outage-mission-2026-11-28/raw-mission-results.json), [replay](results/dashboard-outage-mission-2026-11-28/mission-replay.json), world and identity files are saved with hashes.

Next: add a live Gazebo window for these full search-and-return missions alongside the dashboard.

![Completed native outage mission](results/dashboard-outage-mission-2026-11-28/completed.png)

![Historical outage frame](results/dashboard-outage-mission-2026-11-28/outage.png)
