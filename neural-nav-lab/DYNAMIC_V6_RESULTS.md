# V6 actual moving-obstacle qualification

The frozen planner-assisted PPO stack passed **1000/1000 CPU goals and 100/100 native Gazebo goals**, with zero observed collisions in both qualification cohorts.

| Scenario | CPU goals /250 | CPU collisions | Native goals /25 | Native collisions |
|---|---:|---:|---:|---:|
| crossing | 250 | 0 | 25 | 0 |
| approaching | 250 | 0 | 25 | 0 |
| doorway | 250 | 0 | 25 | 0 |
| double_crossing | 250 | 0 | 25 | 0 |

Selected policy: trained seed 2, with 294,912 cumulative transitions. Three fine-tuning candidates each added 32,768 transitions. An earlier 100-route-per-candidate comparison scored seed 2: 98, seed 0: 97, seed 1: 94 and preserved V5: 93 goals. Seed 2 was fixed before the measured-map revision, which then passed 100 fresh development routes. The same policy bytes were used by the rejected gap-aware candidate; the improvement here comes from separating measured-map routing and independent motion-aware safety, not extra PPO training. Policy and 22 controller modules froze before both final cohorts. Model SHA256: `dd1b92f6453d540bd1a3b56c1dbe7db57b06e50c5bc50ddfcf1e40f0806b869d`.

Actual native moving-body path error: maximum 0.031 m; every actor moved at least 3.386 m from its starting point during its trial. All native objects were physical solids driven continuously by Gazebo VelocityControl, not teleported or GUI-only animated objects.

Minimum measured moving-object clearance after subtracting the 0.22 m vehicle radius: CPU 0.549 m, native 0.477 m. 100/100 native trials came within 2 m of a moving solid. Native safety recorded 88 braking cycles, 6528 avoidance cycles and 1118 best-effort cycles where no candidate met its clearance target. These counts do not imply a formal safety guarantee.

Arrival settling: maximum one-second displacement 0.222 m and final speed 0.069 m/s. The temporal maps cleared 165138 occupied-cell observations in total across native trials.

Every scripted actor in both final cohorts was checked against an unavoided 0.75 m/s nominal flight: all 1,250 CPU and 125 native actor trajectories conflicted. Detours and waiting are therefore substantive; proximity was recorded rather than rewarded.

Measured maximum pose errors: CPU 0.138 m, native 0.120 m. Native scan age reached 0.400 s; all 34 cycles above the 0.35 s acceptance limit recorded zero safe velocity commands.

The global route comes from measured temporal LiDAR occupancy and A*. Predicted object envelopes are not inserted as hard global walls. Motion prediction uses a classical compact-cluster tracker. PPO supplies local waypoint tracking. The independent safety controller owns a separate tracker and receives no route, goal, simulator model poses or obstacle trajectories. Simulator truth is confined to the world driver and evaluation.

## Development comparisons

- Preserved V5 weights with measured-map routing: 20/20 development goals, 0 collisions. This is a small paired development comparison, not either final cohort.
- Selected V6 weights with measured-map routing: 20/20 development goals, 0 collisions. This is a small paired development comparison, not either final cohort.

Previous static-layout regression: 100/100 goals and 0 collisions with the selected weights/new controller.

Development failures are retained under `runs/dynamic_v6/`. The first completed frozen native cohort had 98 goals and two collisions in 100 flights, despite 1000/1000 CPU goals. It was rejected. The next gap-aware candidate passed 98/100 static routes but was stopped after 940 goals in 966 CPU routes with 26 doorway timeouts and zero collisions: its 225/250 doorway gate was mathematically unreachable. Its frozen source and evidence remain under `runs/dynamic_v6_gap/` and `models/planner_ppo_v6_gap/`. Policy ensembles, coverage recovery and smaller comfort margins were also rejected in development. Removing noisy predicted volumes from global hard occupancy, while retaining independent safety prediction and the original 0.66 m comfort target, passed fresh development. Gap-aware static spans, a multi-scan velocity fit and faster transient expiry were developed on separate cases; padded-envelope variants stalled and were also rejected. The transient-only map reached 43/50 goals on the old static layouts, so its incomplete 813/813 dynamic cohort was stopped and archived rather than declared qualified. A separate long-contiguous-surface structural layer was added, and all final cohorts were restarted on new IDs. An intermediate broad-plane structural revision also failed doorway development cases and was discarded. A separate intentionally forced native contact test verified collision notifications; its expected collision is excluded from navigation results.

## Scope and reproduction

These are bounded scripted moving solids in a 10×10×4 m room with Manhattan static surfaces. The controller uses compact vertical-object heuristics, not a general learned human-motion model. Localization errors, headings and delayed LiDAR follow the preserved V5 contract. Arbitrary geometry, adversarial pursuit, dense crowds, unbounded localization drift, realistic acoustic propagation, real flight and multiple drones remain unqualified. Zero observed collisions is a finite-sample result, not proof of safety.

See [DYNAMIC_V6.md](DYNAMIC_V6.md) for exact commands, frozen data splits and development limitations. Earlier qualified stacks and original application files are preserved.

![Qualification](results/dynamic-v6-qualification.png)

![Measured native trajectories](results/dynamic-v6-paths.png)


Automated verification: 61 tests passed. Native contact notifications and observed mover trajectories were checked independently.

Live GUI verification: two additional doorway replays reached the goal without collision. All five enclosing surfaces stayed hidden across two physics restarts; LiDAR, route, trail and sensor-derived motion overlays were present. Evidence: `results/dynamic-v6-live-verification.json`.

![Gazebo perception and route display](results/dynamic-v6-live.png)
