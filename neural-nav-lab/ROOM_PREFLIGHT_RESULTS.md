# Launch admission and blocker validation — 4 December 2026

**Development only; no new qualified navigation model.** Implemented a separate
preflight gate, validated the two blocking hypotheses against their original
measured patches, and tested independent moving-actor controls. Refusals are now
explicit zero-step outcomes. Admitted flights retain the prior controller's
behavior and failures. The working application/default is preserved.

## Preflight behavior

The new v20 profile uses the frozen **v18 fast-pause flight controller**, since
the intervening viewpoint controller regressed the longer CPU case. Before the
first mission step, it copies the measured LiDAR frame, pose, velocity, sensor
age and acceleration into a separate guard instance. It requires a valid fresh
snapshot, the existing timed braking certificate, at least **1.0 m** launch-pose
reserve and at least **1.0 m** reserve after the zero-input braking programme.

This adds a protected-launch-hold requirement. It is stricter than merely finding
some valid departure programme: a refused launch can still have an admissible
moving departure. It is not a general infeasibility theorem and does not change
the existing 0.65/1.0 m admission margins, unknown-motion bounds or sensors.

The check never calls the environment step or sends a mission command. On
refusal the result is `not_admitted`, `mission_started=false`, `steps=0`, with
no control trace. The normal single environment reset still occurs. Native
Gazebo's server and moving actors may advance during setup; zero mission steps
does not mean all simulator time or setup activity is frozen.

An admitted flight starts with its own separate guard and planner. It does not
reuse the preflight guard's history or treat its proof as a future certificate.
Independent evaluation rebuilds the launch check from the saved raw snapshot
and verifies the decision and bounds. **Protocol compliance is recorded
separately from mission success. A correct refusal never passes a navigation
mission or disappears from its denominator.**

## Blocking-hypothesis validation

Reproduced seed 48010000000 with the original v18 controller in a diagnostic
capture run. It again stops at step 10. The captured hypotheses match the
independent guard's hypotheses exactly. Each retained patch belongs to its
original observation time; no nearby current wall patch is substituted.

The evaluator compares those measured points against static and moving scene
surfaces at their source timestamps, using a stated 0.15 m tolerance for noise
and localization offset:

| Blocking hypothesis | Original time | Patch points | Static-surface support | Moving-actor support |
|---|---:|---:|---:|---:|
| Near `[0.766, 8.540, 1.858]`, currently observed | 0.9 s | 5 | 100% | 0% |
| Near `[3.141, 1.365, 2.233]`, retained | 0.3 s | 7 | 100% | 0% |

The third, noncritical hypothesis also has 9/9 points supported by static
surfaces. These are **offline simulator-truth attributions**, not a deployable
immobility classifier. No label, object identity, future actor position or box
enters preflight or flight, and no hypothesis was retired using these labels.
An identical geometric patch can be compatible with either mobility class;
the tests explicitly retain that ambiguity.

The preceding measured-model bound remains relevant: at step 10 no recorded
refuge exists and the optimistic new-refuge reserve upper bound is 0.854 m,
below 1.0 m. The data now confirm that the implicated measurements come from
static scene surfaces in this scenario. They do not authorize bypassing the
guard or establish sensor-only knowledge that the objects cannot move.

## Independent snapshot and actor controls

Four fixed seeds, 49009000000–003, two zones and static/occupied pairs produce
**1,920 correlated hypothetical launch-at-rest snapshots**. These are sensor
streams, not 1,920 physical mission launches. Preflight runs in a separate
instance between two equivalent flight guards.

- Both guards retain exactly identical tracker state, risk forecasts and selected
  controls on all **1,920/1,920** frames.
- Matched moving-actor warning frames remain **471 → 471**. This is warning
  parity, not perfect recall or precision.
- All **41** snapshots with an actual moving-actor surface within 1.0 m are
  refused; none is admitted.
- Preflight admits **102** snapshots and refuses **1,818**. Static scenes account
  for 51 admissions and **909/960 refusals**; occupied scenes have the same counts.

The high static-control refusal rate exposes continuing conservatism and poor
operational availability. It is not presented as a navigation improvement.
Evaluator patch attribution records 2,483 static-supported and 858 moving-actor-
supported hypothesis-patch occurrences; these correlated counts are not unique
objects or learned classification accuracy. Attribution never changes a guard.

## Executed CPU and Gazebo trials

The policy was frozen before fresh seeds 50010000000–003 were executed. Every
profile trial has one reset and zero collisions. All refusals have independently
counted zero mission-step calls. None completes a full navigation mission.

| Case / seed / beacon | Preflight | Mission steps | Baseline v18 steps |
|---|---|---:|---:|
| CPU development / 47010000000 / absent | Refused | 0 | 2 |
| CPU development / 44010000000 / absent | Admitted | 152, then failed | 152 |
| CPU fresh / 50010000000 / absent | Admitted | 8, then failed | 8 |
| CPU fresh / 50010000001 / present | Admitted | 12, then failed | 12 |
| CPU fresh / 50010000002 / absent | Refused | 0 | 14 |
| CPU fresh / 50010000003 / present | Refused | 0 | 1 |
| Native / 47010000000 / absent | Refused | 0 | Not rerun |
| Native / 44010000000 / present | Refused | 0 | Not rerun |
| Native development / 34010001000 / present | Admitted | 13, then failed | Not rerun |

The final native case was deliberately chosen from prior development records to
exercise the admitted branch after the first two native trials refused. It is
not a fresh success case. Its initial launch reserve is 1.00578 m; the two native
refusals have reserves 0.84202 and 0.93716 m.

Across these nine trials: **4 admitted, 5 refused, 9 consistent preflight-protocol
outcomes, 0 complete missions**. The fresh mission result remains **0/4**, including
the two refusals. Admitted CPU cases have identical complete functional mission
data to their baselines after only explicit timing/identity/preflight fields are
excluded. There is no navigation-policy gain hidden behind the new gate.

Admitted runs still fail later refuge admission and task gates. Recorded active
flight deadline misses are 19/152, 1/8, 0/12 and 1/13. No timing improvement is
claimed. The additional native development trial overlapped preservation hashing
and is unsuitable for an isolated compute benchmark. The existing 100 ms flight
gate remains active; preflight/setup work is logged separately.

## Tests and preservation

Ten new targeted tests pass for protected versus merely timed holds, stale and
malformed data, isolated recomputation, zero-step refusal, forged decisions,
world-label independence and patch attribution/ambiguity. Full suite:
**637 passed, 1 failed in 80.94 seconds**. The historical rejected geometry
prototype still fails
`tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`.
No old test or prototype was edited to conceal that failure.

The new candidate freezes **299 inputs**. All 285 parent inputs, 383 preceding
viewpoint evidence files and 135 frozen release inputs verified unchanged. Before
archival, all 9,163 installed immutable lab files verified. Original application
backups/default and the prior static-room 20/20 qualification remain intact.
The PPO SHA-256 is unchanged:
`9fa3eab82f145c31e77abcc5f6624cb7d3b0a3f2c0ab2622e56d814271befb4e`.
No neural weights were trained and no motion-risk bound or guard margin changed.

Primary evidence: `results/room-preflight/development-audit.json`, raw trials,
`blocker-capture`, `blocker-validation.json`, admitted-equivalence digests,
`experiments/room_preflight_shadow_1`, and the frozen candidate, logs and sealed
evidence under `experiments/room_preflight_development_1`.

## Next useful work

Test a **separate, explicitly map-assisted profile** for the measured static
surfaces, with moving actors near walls and map-mismatch counterexamples. A
trusted prior is additional information and must be declared and validated;
it must not be presented as success on the unchanged sensor-only benchmark.
The current sensor-only controller and its refusals should remain available as
the conservative baseline. Preflight hardening alone does not deliver a finished
room-navigation model.

## Reproduce

From `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, use empty output
directories. Refused/failed missions and the known full-suite failure return
nonzero exit codes. The report helper below uses one case per output folder.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PYTHONPATH"
.venv/bin/python -m pytest -q
.venv/bin/python scripts/room_preflight_mission.py --seed 47010000000 --beacon absent --stop-on-safety-failure --output /tmp/launch-refusal
.venv/bin/python scripts/room_preflight_mission.py --seed 44010000000 --beacon absent --stop-on-safety-failure --output /tmp/launch-admitted
.venv/bin/python scripts/report_room_preflight.py /tmp/launch-refusal /tmp/launch-admitted --output /tmp/launch-audit.json
.venv/bin/python scripts/benchmark_room_preflight.py --seed 49009000000 --output /tmp/launch-shadow
.venv/bin/python scripts/capture_launch_hypotheses.py --seed 48010000000 --beacon absent --stop-on-safety-failure --output /tmp/launch-blockers
.venv/bin/python scripts/validate_launch_hypotheses.py /tmp/launch-blockers --output /tmp/launch-blocker-validation.json
source /opt/ros/lyrical/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
export GZ_PARTITION=preflight_native_reproduction
.venv/bin/python scripts/room_preflight_mission.py --backend native --seed 34010001000 --beacon present --stop-on-safety-failure --output /tmp/launch-native
```

Native timing/input histories can vary between runs. The existing compiled
accelerator and local ROS/Gazebo environment are required. No paid services are
used.
