# V8 reveal and re-occlusion experiment

V8 varies physical screen position, thickness and extent, actor distance, rotation, altitude, heading and schedules. The three families are initial hidden reveal, short surveyed re-occlusion and long surveyed re-occlusion. Short/long include fixed 6/10 second position holds with active physics and safety, within the 120 second episode. These holds make observation, disappearance and return measurable. They do not qualify continuous-flight long occlusion.

Re-occlusion actors are 0.8 × 1.4 × 3.3 m boxes; initial-reveal actors are 0.8 × 0.8 × 3.3 m. The wider re-occlusion body provides enough native LiDAR returns for initial track confirmation. These are scripted geometric bodies, not human motion or shape models. Nominal re-occlusion speed is bounded by 0.55 m/s, native tracking feedback by 0.8 m/s, drone command by 0.75 m/s.

The preserved V7 LiDAR pipeline, A* measured map, PPO local follower and independent motion-aware safety remain in use. New world and mission modules are separate. Truth is used only by world driving and evaluation. Track matching metrics use truth after control; they are not input observations or persistent identity guarantees. Simulated acoustics remain an approximation; this campaign is a LiDAR motion-navigation experiment.

The predeclared protocol template is `benchmarks/reveal_v8_protocol.json`. For a fresh run directory, copy it to `runs/reveal_v8/protocol.json` before starting; preserve existing evidence rather than mixing different seeds or source versions.

Run from this lab directory. All compute is local CPU; TensorBoard uses port 6006.

```bash
export PYTHONPATH=$PWD
.venv/bin/python scripts/train_reveal.py --seed 0
.venv/bin/python scripts/train_reveal.py --seed 1
.venv/bin/python scripts/train_reveal.py --seed 2
.venv/bin/python -m pytest -q
.venv/bin/python scripts/validate_reveal_cohort.py
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH
GZ_PARTITION=echorescue_v8_pilot .venv/bin/python scripts/physical_reveal.py --root runs/reveal_v8/native_reacquisition_pilot --seed 12020000001 --count 1 --resume
.venv/bin/python scripts/reveal_campaign.py
.venv/bin/python scripts/monitor_reveal.py
.venv/bin/python scripts/report_reveal.py
.venv/bin/python -m echorescue_nav.reveal_model
.venv/bin/python scripts/gazebo_reveal_live.py --family reoccluded_long --seed 12040000000
```

The campaign waits for all three training runs and the three-case native development pilot. See `runs/reveal_v8/protocol.json` for predeclared splits and gates. Training resumes complete optimizer checkpoints, verifies configuration, and adds only remaining transitions. A completed run performs no training. The campaign resumes evaluator files with exact experiment identity; it is not intended to overwrite a different experiment.

Development compares V7 and three fine-tunes on 30 seeds per family (90 each), starting 12030000000. Selection maximizes goals, minimizes collisions, then mean steps. The selected model and 29 source files freeze before old-family CPU regressions and cold holdouts. CPU: seeds 13000000000–13000000299 per family (900). Native: 13100000000–13100000029 (90), independent fresh Gazebo worlds with actual actor odometry and physical contacts. No holdout tuning is permitted.

CPU gates: ≥855/900 goals, ≥270/300 per family, zero collisions, ≥0.10 m moving-body clearance. Native: ≥86/90, ≥27/30 per family, zero collisions, ≥0.10 m clearance, actor path error ≤0.15 m, displacement ≥0.5 m, arrival settling ≤0.3 m and ≤0.2 m/s. Scenario gates require initial reveal visibility ≤25% then ≥50%; re-occlusion requires initially ≥50%, a prior confirmed cluster, completed geometric gap ≥2/6 s, reacquisition within 2 s of ≥50% visibility, and survey drift ≤0.3 m. Reference reveal distance spread ≥0.5 m. Every nominal mission must conflict with the moving body, and actor paths must avoid static geometry.

Final evidence is in `runs/reveal_v8`, copied with checksums into `models/planner_ppo_v8`. The CPU `difficulty` log field is inherited base-environment metadata; use the explicit `family` and protocol for V8 difficulty classification and curriculum. Native traces contain actual positions, velocities, simulation time, safe commands and control sensor age. Guarded runtime refuses an unqualified or modified model/source. GUI hides the five enclosing surfaces on every server restart and shows measured LiDAR, planned route, flown trail and measured motion predictions. Hidden room visuals retain physical collisions.

See [REVEAL_V8_RESULTS.md](REVEAL_V8_RESULTS.md) for actual results and limitations. V3–V7 and the working EchoRescue app are preserved. Install the qualified candidate with `scripts/install_lab_artifacts.py --model-dir models/planner_ppo_v8`; verify with `--check-only` and `scripts/check_preservation.py`.
