# V13 returning-obstacle recovery experiment

V11's frozen native crossing failure (seed 18110000004, collision 20.52 s, LiDAR restored at 7.88 s) is now development evidence. A new native diagnostic replay of the unchanged V11 controller reached its goal, demonstrating scheduling/sensor-history variability; a single successful replay is not proof of repair. The original failed trace remains unchanged.

V12's frozen first native head-on failure (seed 19110000000) is also now development evidence. Its nonnegative box distance assigned zero to every overlapping prediction, allowing a path through the hazard envelope to tie with a shallower escape. V13 uses signed box clearance and lexicographic best-effort selection: first maximize the minimum signed clearance, then terminal clearance among tied candidates. This ranks envelope penetration rather than treating all overlaps as equal.

V13 adds a separate measured-track veto after normal LiDAR freshness confirmation. It maintains its own timestamped track history through short freshness holds, expires long gaps, expands compact-object bounds for uncertain motion and checks a 1.8 s candidate velocity rollout. A zero follower command is rejected if a measured moving object's envelope reaches the held position. Lateral/retreat candidates can then be selected. No actor identity, trajectory, fault timing or world geometry is read by control. Static point returns and the existing room geofence constrain escape candidates. Invalid pose/velocity returns zero. Freshness confirmation, speed caps and ramp requirements remain independent.

The worlds, native multicopter plant, 64×13 LiDAR, 24-cone acoustic model, noisy pose/IMU and PPO weights are unchanged. The acoustic emergency behavior is the preserved V11 controller. This is a safety-controller revision, not additional PPO training or learned intent prediction. The baseline is V11 acoustic backup, not stop-and-reacquire.

Development uses CPU seeds 20010000000–004, native 20020000000–001 and the retained V11/V12 failures. Final cohorts, fixed before evaluation: CPU 20100000000–029 per family; native 20110000000–004 per family. One physical execution per controller/seed is accepted, including failures; no best-of-replays selection. All 105 nominal routes must independently conflict with an actor and actor paths must avoid static geometry. All controller sources freeze before final evaluation.

The initial promotion gate requires ≥95% goals overall in each backend, ≥90% per family, zero collisions, ≥0.1 m measured moving-body clearance, all independent command-contract audits and native path error ≤0.15 m. One-second arrival settling must remain collision-free with drift ≤0.3 m and speed ≤0.2 m/s. This initial cohort does not replace larger qualification and earlier-family regressions before making a default change. V10 remains the qualified default for its original bounded scope.

```bash
export PYTHONPATH=$PWD
.venv/bin/python -m pytest -q
.venv/bin/python scripts/eval_escape.py --seed 20010000000 --count 5 --out runs/escape_v13/development_paired.json
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH GZ_PARTITION=echorescue_escape_v13_dev
.venv/bin/python scripts/physical_escape.py --root runs/escape_v13/native_development --seed 20020000000 --count 2
.venv/bin/python scripts/freeze_escape.py
.venv/bin/python scripts/eval_escape.py --seed 20100000000 --count 30 --out runs/escape_v13/final_cpu.json
GZ_PARTITION=echorescue_escape_v13_v11 .venv/bin/python scripts/physical_escape.py --controller v11 --root runs/escape_v13/final_native_v11 --seed 20110000000 --count 5
GZ_PARTITION=echorescue_escape_v13_v12 .venv/bin/python scripts/physical_escape.py --controller v13 --root runs/escape_v13/final_native_v13 --seed 20110000000 --count 5
.venv/bin/python scripts/report_escape.py
```

CPU results resume by exact identity; native runs require explicit `--resume`. Both lock outputs and reject configuration mismatches. CPU can be split into disjoint per-family files `final_cpu_<family>.json`. Do not also create a combined final file when using shards. TensorBoard reads `runs/escape_v13/qualification` on local port 6006. All computation is local.

Limitations: bounded single-drone rooms, horizontal scripted actors, working IMU/localization, approximate first-return acoustics, finite ray coverage and heuristic track/uncertainty estimates. Timestamp/command compliance is not a proof of collision freedom. Arbitrary joint failures, dense crowds, realistic acoustics and real aircraft remain unqualified.

After the initial gate passes, the opt-in research runtime and cutaway viewer are:

```bash
PYTHONPATH=$PWD .venv/bin/python -m echorescue_nav.escape_model
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH GZ_PARTITION=echorescue_escape_v13_live QT_QPA_PLATFORM=xcb
.venv/bin/python scripts/gazebo_escape_live.py
```

The runtime refuses incomplete/rejected initial gates or changed frozen sources. The viewer retains the actual LiDAR map/cloud with its measured age, hides active routes while LiDAR is stale and labels acoustic emergency mode. Acoustic returns are not relabelled as LiDAR. The room shell is hidden for the human viewer; its physics and sensor geometry remain active.

The isolated measured-state regression reproduces V12's best-effort command toward the approaching envelope and V13's lateral choice:

```bash
PYTHONPATH=$PWD .venv/bin/python scripts/check_signed_escape.py
```
