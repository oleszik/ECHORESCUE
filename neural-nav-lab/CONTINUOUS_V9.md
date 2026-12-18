# V9 continuous-flight re-occlusion and rapid reversal

The final goal is active from the first control step. There is no programmed hover, survey timer or survey position servo. Independent safety may brake or stop. Occlusion audits require a completed mostly-hidden interval of at least 1 second and at least 0.5 m actual net drone displacement during it. This establishes movement during the encounter, not a guarantee of uninterrupted nonzero velocity.

Three bounded families: `continuous_reocclusion`, `abrupt_reversal`, `occluded_reversal`. In the last case, a rapid reversal must be visible after the completed gap. A rapid reversal transitions between opposite velocities over a 0.2 s world reference ramp; evaluation requires actual velocities above 0.25 m/s on each side, sign change within 0.65 s and a visible turn within 3.5 m of the drone. Native evidence uses odometry, not reference velocity.

V9 raises CPU LiDAR from 32×7 and native LiDAR from 48×5 to 64×13 samples, at 10 Hz and 10 m range. Two CPU pole rays are retained. The PPO input stays 129 features. Development with sparse scans reached goals but failed prior-track audits; those results and source snapshots remain in `runs/continuous_v9/development_v1_source`, `baseline_dev.json`, and `native_pilot`. Dense scans were introduced before training and final cohorts, to observe the farther actor before it disappears. Old V8 source, sensor configuration and models are unchanged.

The preserved A* measured map, PPO local follower and independent LiDAR motion-aware safety are used. No scripted actor state, identity, future schedule or occluder map enters controller inputs. World truth drives physical actors and evaluation only. Motion forecasts come from measured clusters. Actors move horizontally; drone altitude varies, but vertical actor encounters are not covered. This remains a single-drone geometric simulation with bounded pose bias, scan noise/dropout and scan delay; realistic acoustic propagation, arbitrary hidden-state inference and real aircraft remain unqualified.

Protocol: `benchmarks/continuous_v9_protocol.json`, copied to `runs/continuous_v9/protocol.json` for a fresh evidence directory. Three fine-tuning seeds each add 32,768 transitions to V8 (360,448→393,216), with progressive family selection then a mixture. The base V8 model and all three new candidates are compared on 90 development routes, seeds 14030000000–14030000029 per family. All scenario audits must pass for selection; goals, collisions and mean steps rank candidates. Equal goal counts do not establish a success-rate improvement from new weights.

The selected weights and 33 source files freeze before regression and holdouts. Earlier-family CPU regression uses V9 dense scans: 100 static, 100 V6 moving, 90 V7 stress and 90 V8 surveyed cases; each group requires ≥95% goals and zero collisions. These are CPU regressions; previous-family native regressions are not part of this campaign.

Cold CPU: 200 cases per family, seeds 15000000000–15000000199 (600). Cold native: 20 per family, seeds 15100000000–15100000019 (60). CPU gates require ≥570/600 goals, ≥180/200 per family; native ≥57/60 and ≥18/20. Both require zero collisions and ≥0.10 m body clearance after subtracting the 0.22 m vehicle radius. Every occluded trial must record prior confirmed track, completed gap, drone displacement and reacquisition within 2 s of half-visible. Reversal families must record a visible rapid turn; combined cases require it after the gap. Native gates also bound actor path error ≤0.15 m, displacement ≥0.5 m, and 1 s arrival settling ≤0.3 m displacement and ≤0.2 m/s speed. All nominal 0.75 m/s unavoided routes must intersect actors, whose paths must avoid static geometry.

The geometric visibility metric samples 25 points on the nearest body face through physical static geometry: ≤25% starts a gap, ≥50% ends it. It is separate from noisy LiDAR cluster detection. Evaluator truth matches a confirmed cluster within 0.95 m XY; this does not establish persistent identity. Partial returns may sustain a track through a geometric gap, so post-gap confirmation alone does not prove a new track. Re-occlusion bodies are 0.8×1.4×3.3 m boxes; open reversal bodies are 0.8×1.1×3.3 m. Speeds are ≤0.55 m/s nominal, driver feedback ≤0.8 m/s and drone commands ≤0.75 m/s. CPU `difficulty` remains inherited metadata; explicit `family` classifies V9 cases.

From this lab directory, using local compute only:

```bash
export PYTHONPATH=$PWD
.venv/bin/python scripts/train_continuous.py --seed 0
.venv/bin/python scripts/train_continuous.py --seed 1
.venv/bin/python scripts/train_continuous.py --seed 2
.venv/bin/python -m pytest -q
.venv/bin/python scripts/validate_continuous_cohort.py
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH
GZ_PARTITION=echorescue_v9_pilot .venv/bin/python scripts/physical_continuous.py --root runs/continuous_v9/native_confirmed_pilot --seed 14020000200 --count 1 --resume
.venv/bin/python scripts/continuous_campaign.py
.venv/bin/python scripts/monitor_continuous.py
.venv/bin/python scripts/report_continuous.py
.venv/bin/python -m echorescue_nav.continuous_model
GZ_PARTITION=echorescue_v9_live QT_QPA_PLATFORM=xcb .venv/bin/python scripts/gazebo_continuous_live.py
```

Training resumes complete optimizer checkpoints after validating source/configuration, with no extra training on completed runs. Evaluations resume only matching experiment identities. Preserve existing evidence when changing sources or seeds. Qualified runtime checks source/model hashes and refuses unqualified artifacts. TensorBoard runs at `http://127.0.0.1:6006` and monitors the training and qualification logs.

Install a qualified V9 with `scripts/install_lab_artifacts.py --model-dir models/planner_ppo_v9`. This writes only the existing isolated EchoRescue lab namespace, checking original application fingerprints before and after. `--check-only` verifies the installed artifact manifest. See [actual results](CONTINUOUS_V9_RESULTS.md) when qualification is complete.
