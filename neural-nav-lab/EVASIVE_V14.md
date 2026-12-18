# V14 emergency authority through recovery

V12 and V13 remain rejected, with their frozen cohorts retained. The V13 crossing failure at seed 20110000002 is now development evidence. Repeated freshness holds and slow normal recovery ramps can leave a stopped/slowly retreating drone in an approaching actor's path even after correcting the signed-clearance scoring bug.

V14 separates normal navigation recovery from independent emergency movement. The unchanged A*/PPO follower still requires three distinct fresh LiDAR frames and a normal speed ramp. Emergency avoidance may use a single valid fresh LiDAR frame (age ≤0.35 s, command norm ≤0.5) or a valid fresh acoustic frame (age ≤0.2 s, command norm ≤0.4). It can therefore continue a measured lateral escape during normal reacquisition/ramp. If neither sensor is fresh, or pose/velocity is nonfinite, the command is zero. This is an explicitly changed command contract, not a claim that the old zero-during-reacquisition contract passed.

A separate independent audit verifies the emergency sensor source, freshness and cap on every emergency command, while checking the original three-scan/ramp contract for normal navigation. Actual contacts and swept collision tests remain unchanged. Passing a command audit is not proof of collision freedom.

Emergency LiDAR activation requires a compact confirmed moving track, excluding measured static spans. Fresh acoustic proximity can initiate a lateral escape during LiDAR loss. A short escape commitment bridges transient freshness holds; signed candidate rollouts constrain measured returns, uncertain moving-object bounds and the room geofence. The controller does not read actor identities, true positions, world boxes, motion schedules or outage timing. Normal planning/policy weights are unchanged. No new PPO training is claimed.

The single-drone world distribution, physical multicopter, native 64×13 LiDAR, pose/IMU errors, acoustic approximation, collision checks and actor speeds remain the V11 distribution. Acoustic measurements use 24 cones × five rays, 6 m range, noise, dropout and quantized time of flight from current geometry. They do not read LiDAR. This is not a realistic acoustic wave solver.

Development: CPU 21010000000–002, native 21020000000, retained prior failures. Earlier V14 development revisions and traces remain retained. Final: CPU 21100000000–029 per family (90 flights), native 21110000000–004 per family (15 flights), one accepted execution per seed. This is a new single-candidate cohort; prior-version rates on different cohorts are not a paired causal comparison. No final seed is used for tuning.

The initial gate requires ≥95% overall goals per backend, ≥90% per family, zero collisions, moving-body clearance ≥0.1 m, all emergency/normal command audits, native actor path error ≤0.15 m, and collision-free one-second arrival settling with drift ≤0.3 m and speed ≤0.2 m/s. Source and model freeze before final evaluation. All 105 nominal routes must conflict with actors and actor paths must avoid static geometry.

```bash
export PYTHONPATH=$PWD
.venv/bin/python -m pytest -q
.venv/bin/python scripts/eval_evasive.py --seed 21010000000 --count 3 --out runs/evasive_v14/development_v3.json
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH GZ_PARTITION=echorescue_evasive_v14_dev
.venv/bin/python scripts/physical_evasive.py --root runs/evasive_v14/native_development --seed 21020000000 --count 1
.venv/bin/python scripts/freeze_evasive.py
.venv/bin/python scripts/eval_evasive.py --seed 21100000000 --count 30 --out runs/evasive_v14/final_cpu.json
GZ_PARTITION=echorescue_evasive_v14_final .venv/bin/python scripts/physical_evasive.py --root runs/evasive_v14/final_native_v14 --seed 21110000000 --count 5
.venv/bin/python scripts/report_evasive.py
```

CPU results resume by exact identity; native resumption requires `--resume`. Output locks and hashes reject mixed experiments. CPU may use disjoint per-family `final_cpu_<family>.json` shards instead of a combined file. Local TensorBoard uses `runs/evasive_v14/qualification` on port 6006.

V10 remains the qualified default within its original bounded scope. Any V14 initial success is opt-in research pending larger native qualification and earlier-family regression. Multiple drones, arbitrary joint sensor failures, localization loss, dense crowds and real aircraft remain deferred.

Native trials may also run as three disjoint per-family shards with `--families <family>` and `--root runs/evasive_v14/final_native_v14_<family>`, each with its own Gazebo partition. Do not also generate a combined root. The reporter verifies the exact 15 unique family/seed executions.
