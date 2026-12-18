# V8 actual reveal and re-occlusion results

Frozen model: **900/900 CPU goals and 90/90 native Gazebo goals**, 0 CPU and 0 native collisions.

| Scenario | CPU goals/300 | Native goals/30 | Native minimum body clearance |
|---|---:|---:|---:|
| varied_reveal | 300 | 30 | 0.492 m |
| reoccluded_short | 300 | 30 | 0.353 m |
| reoccluded_long | 300 | 30 | 0.309 m |

Clearance subtracts the 0.22 m drone radius. CPU minimum 0.418 m; native minimum 0.309 m. Native actor tracking error ≤0.015 m, actor displacement ≥1.600 m, survey position error ≤0.109 m.

- reoccluded_short: every native episode completed a geometric visibility gap of at least 3.98 s. Maximum delay from half-visible to a confirmed matching LiDAR cluster: 0.40 s. Completed measured-cluster absence ranged from 4.04 to 5.74 s across episodes.
- reoccluded_long: every native episode completed a geometric visibility gap of at least 7.96 s. Maximum delay from half-visible to a confirmed matching LiDAR cluster: 0.48 s. Completed measured-cluster absence ranged from 7.88 to 9.72 s across episodes.

Visibility means a 25-point nearest-face ray test through the real screen: ≤25% starts the gap, ≥50% ends it. This is a geometric audit, not a LiDAR detection percentage. Re-occlusion trials require a previously confirmed moving cluster and a confirmed cluster after return; evaluator truth associates clusters within 0.95 m in XY. This does not prove persistent identity or hidden-motion inference. Tracker absence and geometric gap are separate metrics.

Sensor age reached 0.400 s. All 11 control cycles older than 0.35 s commanded zero safe velocity. Safety reported 1331 best-effort cycles where no candidate met its comfort target. Zero observed collisions is finite-sample evidence, not a safety guarantee.

## Training and regression

- Candidate 0: 90/90 development goals, 0 collisions, mean 208.40 steps.
- Candidate 2: 90/90 development goals, 0 collisions, mean 210.81 steps.
- Candidate 1: 90/90 development goals, 0 collisions, mean 210.92 steps.
- Candidate base: 90/90 development goals, 0 collisions, mean 210.93 steps.

Selected 0. Three local CPU fine-tunes each added 32,768 transitions to V7 (327,680→360,448). Selection included unchanged V7 and used goals, collisions, then mean steps on 90 development cases. Equal success counts do not demonstrate a success-rate advantage for new weights. The selected model and 29 source files froze before final evaluation. SHA256: `9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.

Static CPU regression: 100/100 goals, 0 collisions.

V6 moving CPU regression: 100/100 goals, 0 collisions.

V7 stop/start and occlusion CPU regression: 90/90 goals, 0 collisions.

All 990 holdout scenes have a verified conflict with the unavoided 0.75 m/s mission route, and actors avoid static geometry. Randomized reveal reference distance spans 1.013 m. The automated suite passed 69 tests; completed-run resumption preserved checkpoint and training-record bytes.

## Scope and next step

The short and long scenarios include predefined 6 s and 10 s survey position holds. Physics, sensing, collision detection and safety remain active, and these holds count toward the 120 s mission limit. The actor is seen, disappears behind the screen, then returns around departure. A position servo handles the survey hold; PPO follows measured-map waypoints during navigation. This qualifies surveyed re-occlusion and early departure, not arbitrary long occlusion during continuous flight. Re-occlusion uses 0.8 × 1.4 × 3.3 m scripted boxes, widened to obtain reliable initial native LiDAR clusters; initial-reveal bodies are 0.8 × 0.8 × 3.3 m. These are bounded geometric tests, not human models.

Planning uses measured occupancy and independent LiDAR motion safety. Actor truth drives world motion and audit metrics only. The controller knows its own fixed survey timer, not actor schedules or true positions. Physical screens occlude native LiDAR. V7 source and models and the original application are preserved. Native regressions for old families were not repeated in this V8 campaign; their new-weight regressions are CPU only.

Next: remove the survey hold, test continuous-flight re-occlusion with abrupt reversals on fresh cohorts, then consider multiple drones. Real aircraft, realistic acoustic propagation, dense crowds and arbitrary sensor outages remain unqualified.

Commands and gates: [REVEAL_V8.md](REVEAL_V8.md).

![Actual native speed and geometric visibility](results/reveal-v8-motion.png)


Two additional GUI replays reached the goal without collision, each with a completed long visibility gap and measured-track reacquisition. Five enclosing surfaces stayed hidden across three server starts. Both survey and navigation phases and live LiDAR/route/trail overlays were observed. These replays are separate from the 90-flight holdout. Evidence: `results/reveal-v8-live-verification.json`.

![Live V8 Gazebo demo](results/reveal-v8-live.png)
