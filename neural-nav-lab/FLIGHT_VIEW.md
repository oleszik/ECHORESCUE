# Live drone perception and flight-plan view

Start the v3 Gazebo demo using `scripts/gazebo_planned_live.py`. The native window now includes a **Drone perception & flight plan** panel and read-only overlays in the 3D scene.

## 3D legend

- **Yellow line and dots:** the current A* route through the sensor-built map. It changes when the planner replans; it is not a scripted or guaranteed future trajectory.
- **Magenta sphere:** the exact next waypoint returned to the PPO follower.
- **Cyan line:** the actual path already flown in the current episode.
- **Orange points:** the current native LiDAR returns transformed into world coordinates using measured attitude and localized pose.
- **Pink/red points** (Map 3D toggle): occupied voxel centres accumulated from sensor returns.
- **Green sphere:** the given goal estimate. The orange quadrotor is the vehicle.

The old static start-to-goal guide was removed to avoid confusing it with the real trail. Route, Trail, LiDAR 3D, Map 3D and Waypoint checkboxes control the overlays. The room cutaway remains active across physics restarts.

## What the side panel shows

The LiDAR plot is centred on the drone, with forward pointing up. Point colours indicate return height relative to the drone: orange below, cyan near its level and blue above. This is actual LiDAR data, not an RGB camera feed.

The top-down map shows a horizontal slice at the drone's altitude:

- Dark cells: unknown space.
- Pale cells: space observed by sensor rays.
- Red cells: occupied cells built from LiDAR endpoints.
- Amber cells: planning inflation/clearance and the configured geofence.

The plan, active waypoint, goal and flown trail are projected onto this map. The 3D overlay preserves elevation. The planner treats unknown cells optimistically with extra cost, so a displayed route may change as more geometry is observed.

Counters show replans, map updates, LiDAR returns and sensor age. Between flights, the display explicitly clears the previous route/scan while a fresh server and map start. Data update at approximately 5 Hz; the controller still runs its existing loop.

## Integrity and verification

This display observes the original planner by delegation and records its exact returned waypoint. It does not supply geometry or commands back to the policy. It reads only sensor measurements, pose/goal estimates, the planner's map/path and the actual trajectory.

The 3D markers live only in the GUI process. They do not enter server-side LiDAR or collision geometry. The qualified model and frozen planning source remain unchanged.

Tests compare controller actions and sensor maps with and without the observer, and verify the body-to-world sensor transform. The expanded automated suite passes 61 tests, including observer invariance for the gap-aware dynamic profile. Native flights were also run with the display active.

Live data and audit: `results/planner_v3_live/flight_view.json` and `cutaway_audit.json`. An internal Gazebo screenshot is saved to `results/planner_v3_live/perception-view.png` once a flight has an active plan.

## Rebuild and launch

```bash
source /opt/ros/lyrical/setup.bash
cmake -S gui_cutaway -B gui_cutaway/build
cmake --build gui_cutaway/build -j2
export GZ_PARTITION=echorescue_flight_view QT_QPA_PLATFORM=xcb
.venv/bin/python scripts/gazebo_planned_live.py --family u_trap
```

The panel can be moved or resized like other Gazebo cards. Close Gazebo to stop the repeating demo.


## Moving-obstacle view

The opt-in dynamic viewer is `scripts/gazebo_dynamic_live.py`. Its guarded loader requires the measured-map bundle to pass both qualification cohorts first. It uses the same persistent room cutaway, measured LiDAR, map, route and actual trail, and adds **violet 1.2-second motion forecasts** from sensor-derived tracks. Purple boxes are actual simulated moving solids. The Prediction checkbox toggles forecast markers; the markers do not enter physics, sensing or control.

Dynamic live evidence is written to `results/planner_v6_measured_live/`. The cutaway audit additionally records `motion_segments`, so visible forecast content can be checked alongside `hidden_boundaries=5`, `still_visible=0` and `overlay_ready=true`. Forecasts are approximate estimates, while the yellow route is the planner's current intention; neither is a promise of the future flight path.
