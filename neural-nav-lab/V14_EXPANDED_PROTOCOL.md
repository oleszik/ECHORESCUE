# V14 expanded qualification protocol

The already-frozen V14 controller and PPO weights are unchanged. This follow-up uses 60 new native flights (20 per encounter family, seeds 22200000000–019) and 470 earlier-family CPU routes: static 100 (22100000000–019 per family), V6 moving 100 (22110000000–024), V7 90 (22120000000–029), V8 90 (22130000000–029), V9 90 (22140000000–029).

Every earlier-family environment receives the actual V14 shield and an independently simulated acoustic sensor at the current physical CPU pose/geometry. The PPO features remain unchanged. Dense LiDAR, localization faults, original world distributions and mission holds stay with their prior profile. All commanded traces are independently audited under the V14 normal/emergency contract. This is not a LiDAR-only substitute for the V14 controller.

Gates fixed before evaluation: native ≥95% overall goals, ≥90% per family, zero collisions, minimum moving-body clearance ≥0.1 m, actor path error ≤0.15 m, all command audits and collision-free arrival settling (≤0.3 m drift, ≤0.2 m/s speed). Each CPU profile requires ≥95% goals, zero collisions and all audits. Static and earlier-family native flights are not part of this follow-up. No model promotion if either gate fails; no tuning or selecting retries on this cohort.

Controller/model hashes are checked against `experiments/evasive_v14/frozen.json`. Harness/protocol hashes and scenario geometry validation are frozen separately under `experiments/v14_expanded`. The original V14 initial cohort stays separate. One physical execution per seed, including failures, is accepted. Infrastructure failures before a recorded completed execution are retained in logs and explicit `--resume` is required.

Run from the lab directory with `PYTHONPATH=$PWD`. CPU:

```bash
.venv/bin/python scripts/regress_evasive.py --profile static --seed 22100000000 --out runs/v14_expanded/static_regression.json
.venv/bin/python scripts/regress_evasive.py --profile v6 --seed 22110000000 --out runs/v14_expanded/v6_regression.json
.venv/bin/python scripts/regress_evasive.py --profile v7 --seed 22120000000 --out runs/v14_expanded/v7_regression.json
.venv/bin/python scripts/regress_evasive.py --profile v8 --seed 22130000000 --out runs/v14_expanded/v8_regression.json
.venv/bin/python scripts/regress_evasive.py --profile v9 --seed 22140000000 --out runs/v14_expanded/v9_regression.json
```

Native, one distinct partition per family (`head_on`, `crossing_loss`, `screened_approach`):

```bash
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH GZ_PARTITION=echorescue_v14_expanded_head_on
.venv/bin/python scripts/physical_evasive.py --families head_on --seed 22200000000 --count 20 --root runs/v14_expanded/native_head_on
```

Replace the family, partition and output root together for the other two families. CPU JSON resumes by exact identity; native requires `--resume`. No new PPO training is claimed.
