# V11 near-conflict acoustic backup experiment

V10 remains the qualified default. This experiment changes outage placement: 4.8–5.2 s of LiDAR delivery loss begins at 2.6–3.0 s, during head-on/crossing encounters. Every seeded nominal straight flight is checked for an actor collision. The `screened_approach` family adds a side barrier; its name does not assert a fully occluded actor. Rooms are 10×10×4 m, actor nominal speed 0.48–0.55 m/s, horizontal motion, random quarter-turn layouts and sensor heading. IMU/noisy localization remain available. Fault timing is environment-only.

Paired controllers share the exact V10/V9/V8 PPO weights and LiDAR-based A* follower. The baseline is V10 stop-and-reacquire. Backup holds route progress during stale LiDAR and permits an independent acoustic emergency sidestep/retreat (command norm ≤0.4, physical target ≤0.6 m/s). Each command requires a fresh acoustic frame (age ≤0.2 s); simultaneous stale acoustics command zero. LiDAR recovery still confirms three distinct scans and ramps the normal follower. A zero command is not zero instantaneous physical velocity.

Acoustic sensing is independent of LiDAR: 24 cones × five rays, 6 m range, original fixed cone spread, 4 cm Gaussian noise, 4% per-cone dropout, 343 m/s propagation speed and 50 µs time quantization. Returns expose cone-axis bearing only, never the exact subray or actor identity. Sensor physics uses actual world geometry and current physical actor poses in Gazebo, as a simulated sensor must; these are not inputs to the controller. Its 1 s point-clearance check uses uncertain cone returns, not an oracle motion forecast. This remains an approximate first-return acoustic model without diffraction, multipath or reverberation.

The experiment isolates the backup guard. No PPO training is claimed: the new behavior is outside the learned policy. Development revisions and their failures are retained. Frozen-source final results must be reported even if they fail; no tuning on that cohort. Promotion requires ≥95% overall goals, ≥90% per family, zero collisions, all modality/freshness/cap audits and native actor path error ≤0.15 m. Minimum measured moving-body clearance must be ≥0.1 m. Paired baseline is a negative control on this new scope, not a retraction of its earlier bounded qualification.

Development seeds: CPU 18010000000–004; native 18020000000–001. Final seeds, fixed before evaluation: CPU 18100000000–029 per family and native 18110000000–004 per family. Final results contain 180 CPU and 30 native executions (half per controller). No final scene may be used to tune this candidate.

Reproduce from the lab directory:

```bash
export PYTHONPATH=$PWD
.venv/bin/python -m pytest -q
.venv/bin/python scripts/eval_conflict.py --seed 18010000000 --count 5 --out runs/conflict_v11/development_final.json
# Freeze before final evaluation; the command refuses an existing frozen record.
.venv/bin/python scripts/freeze_conflict.py
.venv/bin/python scripts/eval_conflict.py --seed 18100000000 --count 30 --out runs/conflict_v11/final_cpu.json
source /opt/ros/lyrical/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH GZ_PARTITION=echorescue_conflict_v11_final
.venv/bin/python scripts/physical_conflict.py --root runs/conflict_v11/final_native_hold --seed 18110000000 --count 5
.venv/bin/python scripts/physical_conflict.py --backup --root runs/conflict_v11/final_native_backup --seed 18110000000 --count 5
.venv/bin/python scripts/report_conflict.py
```

Interrupted evaluations resume by exact identity. CPU JSON automatically resumes completed rows. Native commands require `--resume` explicitly. Each writes a single-worker lock. TensorBoard metrics are written by the report under `runs/conflict_v11/qualification`. Candidate files live separately under `experiments/conflict_v11`; earlier qualified models/source stay untouched.
