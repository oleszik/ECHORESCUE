# Generalization qualification, version 4

This campaign extends the frozen V3 planner-assisted PPO stack to five unseen layout generators: connected rooms, alternating corridor baffles, an extended U-shaped dead end with an outer obstruction, forced climb/descent gates, and rooms with reversed doorway offsets. Each mission is rotated by a random quarter turn. Start/goal heights vary; vertical-gate missions deliberately start low. All obstacles are static inside the existing 10 × 10 × 4 m room.

The runtime controller receives LiDAR, localized position, velocity and the goal. It receives no obstacle boxes or witness routes. Global navigation is voxel mapping and A*. PPO tracks the next local waypoint; an independent predictive shield checks proposed velocities. Collision checks and witness routes belong to the evaluator. Every generated non-control route blocks the straight line, and each generator validates a witness at 0.5 m radius.

## Frozen protocol and scope

The predeclared protocol is `runs/generalization_v4/protocol.json`. Three independent PPO fine-tuning seeds start from V3 and each add 65,536 transitions. Per-worker progressive difficulty switches layouts every 2,048 transitions. Additional dense LiDAR noise is Gaussian, standard deviation 0.025 m, with independently missing 4% of rays. Native trials corrupt actual Gazebo LiDAR; there is no analytic LiDAR fallback.

Development: 100 CPU routes per candidate, seed IDs 2200000000–2200000019 in each family. Selection maximizes success, then minimizes collisions and route steps. The selected artifact is copied to `models/planner_ppo_v4/model.zip` and hashed before the final holdout begins.

Final CPU: 1,000 routes, 200 per family, IDs 3300000000–3300000199. Gate: at least 950 goals, at least 180 goals per family, zero collisions. Final Gazebo: 100 fresh-server trials, 20 per family, IDs 3400000000–3400000019. Gate: at least 95 goals, zero observed collisions, plus a one-second arrival settle with displacement ≤0.3 m and final speed ≤0.2 m/s. Seeds never overlap training (training scene IDs <2³¹) or development.

This is a bounded simulation qualification. Localization is exact, heading remains zero in Gazebo, no extra transport delay is injected, and arbitrary mesh geometry, moving people, real acoustic propagation, real flights and multi-drone behavior are outside this campaign. A successful trial is not proof of safety. Resumption restores model/optimizer/curriculum counters, rather than reproducing interrupted environment RNG states exactly.

## Reproduce locally

From this lab directory (the ROS path must be retained in `PYTHONPATH`):

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/train_generalization.py --seed 0
.venv/bin/python scripts/train_generalization.py --seed 1
.venv/bin/python scripts/train_generalization.py --seed 2
.venv/bin/python scripts/generalization_campaign.py
.venv/bin/python scripts/report_generalization.py  # only after both gates pass
.venv/bin/python -m echorescue_nav.generalization_model --family nested_deadend
```

The campaign can be restarted: evaluation outputs are incremental and identity checked; completed trials are skipped. Each native trial uses a fresh Gazebo server, a separate transport partition per worker, real multicopter dynamics and native sensors. Up to five local workers run concurrently, one isolated transport partition per layout family. Logs, per-trial traces and TensorBoard event files are under `runs/generalization_v4/`; TensorBoard at http://127.0.0.1:6006/ watches the parent `runs/` directory. The qualified V3 bundle is preserved throughout.

## Evidence so far

- 5,000 generated scenes validated: 1,000 per family, all direct routes obstructed, all witness routes collision-free at 0.5 m.
- Automated suite: 34 tests passed.
- Frozen V3 baseline on the first 15 V4 development routes: 15 goals, zero collisions. These development routes are not the final benchmark.
- All three fine-tuning runs completed 65,536 new transitions (196,608 cumulative): seed 0 in 488.0 s, seed 1 in 496.7 s, seed 2 in 502.1 s. Each scored 100/100 development goals with zero collisions. Seed 0 was selected at 84.85 mean steps, versus 87.69 and 90.93.
- A no-op checkpoint resumption was executed and verified to preserve the completed training evidence.
- Training and final qualification results are recorded incrementally by `campaign_status.json`, `selection.json`, `final_cpu.json` and `final_native.json` under the campaign directory. Do not infer completion from the presence of a model checkpoint.

After qualification, the native viewer can be launched with the preserved cutaway and live LiDAR, A* route, waypoint and actual flight trail:

```bash
export DISPLAY=:0 QT_QPA_PLATFORM=xcb
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
export GZ_PARTITION=echorescue_v4_view
.venv/bin/python scripts/gazebo_generalization_live.py --family connected_rooms
```

The viewer refuses to load a V4 model that has not passed both gates, or whose source/model checksums differ.
