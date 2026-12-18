# Complete native mission through the dashboard — 2026-11-28

**Passed on its first dashboard launch.** Backend: native headless Gazebo, scenario: doorway search and return, beacon: present, seed: 25000000000. This is a demonstration using the frozen controller, not a new qualification cohort.

The mission confirmed the synthetic distress beacon, returned to its recorded home and completed the continuous two-second stable hold. It used one reset at startup; the world, sensor clocks and moving obstacle continued through all phases.

| Actual measure | Result |
|---|---:|
| Collisions | 0 |
| Command audit | 678/678 commands checked, passed |
| Simulation duration | 67.8 s |
| Wall duration including startup | 87.4 s |
| Final true-home error | 2.15 cm |
| Maximum hold drift | 11.08 cm |
| Final hold speed | 0.0168 m/s |
| Minimum body clearance | 0.524 m |
| Maximum actor path error | 0.0093 m |

Phase events: search began at 23.2 s; return began at 25.2 s; home arrival at 64.8 s; stable hold began at 65.8 s; complete at 67.8 s. The raw command trace was independently re-audited and checked for continuous step numbering. The policy checksum and all frozen navigation/mission sources remain unchanged. No training or code changes were needed.

The completed result and replay remain at http://127.0.0.1:8000/neural-navigation. To repeat, select **Doorway search and return**, **Native Gazebo (headless)**, **Present**, seed **25000000000**, then **Start mission**. Native sensor scheduling can change exact trajectories and timing between runs.

[Full summary](results/dashboard-native-mission-2026-11-28/summary.json) · [Raw mission and command trace](results/dashboard-native-mission-2026-11-28/raw-mission-results.json) · [Replay](results/dashboard-native-mission-2026-11-28/mission-replay.json)

Next: run the crossing-with-LiDAR-outage scenario through these same controls to inspect recovery behavior.

![Completed native dashboard mission](results/dashboard-native-mission-2026-11-28/completed.png)
