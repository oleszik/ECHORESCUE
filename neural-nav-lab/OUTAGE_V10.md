# V10 LiDAR outage recovery and randomized hidden turns

V10 suppresses delivery of every new LiDAR scan for seeded windows, retaining the last measured scan and its original timestamp. No max-range/free-space substitute is used. IMU and noisy pose remain available, physics and actor motion continue, and the final goal stays active. This is a controller-side LiDAR transport-loss simulation, not an IMU failure or a simulated hardware power cycle.

Three families: `short_outage` (1.0–1.4 s loss starting at 5.0–5.2 s), `long_outage` (2.6–3.0 s at 5.0–5.2 s), and `hidden_turn_outage` (2.6–3.0 s at 4.0–4.2 s). In the last family the actor reverses at 5.0–5.25 s while LiDAR is stale and its sampled face is ≤25% visible through physical geometry. Turn speed is seeded in 0.48–0.55 m/s and return extent varies. These schedules are world/fault inputs only; neither PPO nor the safety controller receives them.

The independent safety controller detects stale/invalid measured frames, commands zero, and flushes motion-track history while preserving static evidence. Recovery requires three distinct fresh scans (age ≤0.35 s), followed by a one-second command-norm ramp from 0.15 to 0.5 (physical velocity targets 0.225→0.75 m/s). The policy agent has its own gate; the safety controller enforces the contract even against a full policy command. Zero velocity commands do not stop a moving vehicle instantaneously; native physics, contacts and clearance are tested throughout braking. This is a conservative freshness/confidence heuristic, not Bayesian intent inference.

The 64×13 LiDAR, 129-feature PPO observation, A* measured map, pose bias/walk, scan noise/dropout, timestamp registration and base motion safety remain from V9. New modules preserve the frozen V9 source and model. A separate trace auditor checks actual control-frame timestamps and validity, stale commands, distinct-scan confirmation and ramp limits without calling the production gate. `dropped_scans` counts suppressed scan-consumption calls; repeated access to a native packet may be counted more than once. Fault duration and staleness are audited from timestamps, not that counter.

Three fine-tunes each add 16,384 transitions to the selected V9 weights (360,448→376,832), using four workers and a short-loss/long-loss/hidden-turn curriculum (1,024 worker steps per stage, then mixture). Development compares V9 weights and all fine-tunes with the same recovery controller on 60 matched routes (20 seeds per family starting 16030000000). All scenario/trace audits must pass before ranking by goals, collisions and mean steps. A separate legacy-controller comparison uses unchanged V9 weights on the same 60 routes. A recovery-contract violation in that legacy control is not an observed collision or proof of general unsafety; the old controller was qualified under its earlier scope.

Protocol template: `benchmarks/outage_v10_protocol.json`; copy it to `runs/outage_v10/protocol.json` for a fresh evidence directory. Selected weights and 38 source files freeze before regressions and cold cohorts. Earlier-family CPU regressions use V10 recovery and dense scans: 100 static, 100 V6, 90 V7, 90 V8 and 90 V9 routes (470); each group needs ≥95% goals and zero collisions. Earlier-family native regressions are not repeated in this campaign.

Cold CPU: 200 seeds per family starting 17000000000 (600). Cold Gazebo: 20 per family starting 17100000000 (60), with fresh servers, actual actor odometry, physical contacts and relative swept collisions. CPU needs ≥570/600 goals, ≥180/200 per family; native ≥57/60, ≥18/20. Both require zero collisions and ≥0.10 m moving-body clearance after subtracting the 0.22 m drone radius. Every case must show prior and post-outage actor tracking, confirmed post-outage track within 2 s, a completed stale interval ≥0.7 s short or ≥2.2 s long, zero stale commands, fresh-confirmed release within 2 s, and a passing independent trace audit. Hidden-turn cases additionally require a blinded physical hidden reversal and ≥0.2 m actor motion during loss. Native bounds actor path error ≤0.15 m, displacement ≥0.5 m, and one-second arrival settling ≤0.3 m and ≤0.2 m/s. All unavoided nominal routes must conflict with an actor, and actor paths avoid static geometry.

Run locally from this lab directory:

```bash
export PYTHONPATH=$PWD
.venv/bin/python scripts/train_outage.py --seed 0
.venv/bin/python scripts/train_outage.py --seed 1
.venv/bin/python scripts/train_outage.py --seed 2
.venv/bin/python -m pytest -q
.venv/bin/python scripts/validate_outage_cohort.py
.venv/bin/python scripts/eval_outage.py --controller legacy --count 20 --seed 16030000000 --out runs/outage_v10/dev_legacy.json
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH
GZ_PARTITION=echorescue_v10_pilot .venv/bin/python scripts/physical_outage.py --root runs/outage_v10/native_audited_pilot --seed 16020000200 --count 1 --resume
.venv/bin/python scripts/outage_campaign.py
.venv/bin/python scripts/monitor_outage.py
.venv/bin/python scripts/report_outage.py
.venv/bin/python -m echorescue_nav.outage_model
GZ_PARTITION=echorescue_v10_live QT_QPA_PLATFORM=xcb .venv/bin/python scripts/gazebo_outage_live.py
```

The optional `scripts/prefetch_outage_regressions.py` can run in another terminal while the campaign waits/trains, to compute independent regression groups in parallel. Exact identities and output locks prevent mixing results. Training resumes complete optimizer checkpoints with configuration checks; a completed run adds no transitions. TensorBoard remains at `http://127.0.0.1:6006` for `runs/outage_v10`. The guarded runtime refuses unqualified/modified artifacts. Install with `scripts/install_lab_artifacts.py --model-dir models/planner_ppo_v10`; `--check-only` verifies the artifact manifest and the installer checks original application fingerprints before/after.

The GUI hides room enclosing surfaces across restarts. Stale/reacquiring modes retain the last measured cloud/map with its true age, withhold active route and motion forecasts, and display the health mode. Healthy navigation shows the actual measured map, route, trail and tracked-motion predictions. The actor remains visible to the human while its LiDAR deliveries are withheld from control.

Scope: single-drone, bounded room, scripted horizontal boxes, known goal and available IMU/localization. Outages occur while the actor is ahead, rather than arbitrary imminent-contact blindness. A zero-command hold is not guaranteed safe against an actor approaching a stationary drone from any direction. Post-outage cluster matching uses evaluator truth within 0.95 m XY; persistent identity and hidden-motion prediction are not established. Realistic acoustics, acoustic backup during these outages, arbitrary fault timing, dense crowds, heading drift and real aircraft remain unqualified. See [actual results](OUTAGE_V10_RESULTS.md).
