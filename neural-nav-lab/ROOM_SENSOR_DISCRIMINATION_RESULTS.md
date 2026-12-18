# Controlled sensor discrimination benchmark — 5 December 2026

**Completed 3,456 synthetic sequences / 27,648 frames in 6.46 s.** The useful result is geometric: a 14 cm lateral viewpoint change exposed a thin obstacle missed by every stationary ray pattern. Simply increasing ray count did not resolve occlusion or reliably distinguish foreground bodies from static-source measurement errors. This is an offline sensor-component benchmark, not mission qualification; the moving-room model remains unqualified.

![Controlled sensor results](results/room-sensor-discrimination/benchmark.png)

## What was implemented and run

The new benchmark compares baseline 1,666 rays, responsive 15-ray attention and dense 117-ray attention. It uses eight scans at 0.1 s intervals, stationary or moving laterally at 0.2 m/s (14 cm across the scan sequence). It tests four scene classes: static wall/edge geometry, a thin crossing actor at 0.4 m/s, a stationary thin actor between beams, and a thin actor behind a mapped column. Thin bodies measure 3 × 2 × 20 cm, do not penetrate static geometry, and are evaluator-only inputs to clean ray casting.

Treatments use range-noise standard deviations 0, 0.025 and 0.05 m, residual pose error bounds 0, 0.03 and 0.06 m per axis, and 16 trial seeds per combination. Four-percent independent dropout is applied. Baseline randomness is paired across sensor profiles/treatments; added rays use a separate RNG. There are 216 treatment groups, each with 16 sequences; treatments sharing trial seeds are not statistically independent. The sixteen-trial fractions are small controlled samples, not production reliability estimates.

Attention receives a shared ideal initial static baseline return, never the actor location. It is an intentionally favourable source-selection condition, not the mission's uncertain-source association. The statistic is an all-return signed map-residual gate, using the existing limits [−0.06, +0.10] m within a fixed angular source ROI. It is **not the full runtime component-ownership rule, registration, tracker, provisional bank, guard or risk-retirement pipeline**. Pose error is residual uncompensated registration error in this component experiment; the runtime's robust translation registration is not run here. In the stationary static treatment the ROI mostly samples the wall; lateral motion brings the nearby edge into the ROI. A source residual alarm is not proof of a real moving object, and an absent alarm does not grant clearance.

## Main results

For stationary scans with 2.5 cm range noise and up to 3 cm residual pose error per axis:

| Ray profile | Static sequences with residual alarm | Sampled crossing-actor sequences without alarm | Crossing alarm absent from paired static sequence |
|---|---:|---:|---:|
| Baseline | 11/16 | 4/16 | 1/16 |
| Responsive +15 | 11/16 | 2/16 | 3/16 |
| Dense +117 | 13/16 | 3/16 | 0/16 |

These rates concern the deliberately isolated residual gate. They cannot be described as the deployed guard's false-positive or false-negative rate. In particular, most crossing-scene alarms also occur in their paired static scenes; counting every alarm as successful actor detection would be misleading. At 5 cm range noise, all 16 static sequences alarm for each profile under this pose treatment. Gaussian errors are unbounded; this benchmark does not establish a deterministic measurement envelope.

In clean geometry, all three stationary patterns miss the fixed between-beam body for every scan in every sequence: **16/16 geometric misses** per profile. With the controlled lateral viewpoint, **0/16 geometric misses** remain for each pattern. Geometric sampling is deterministic for each profile/view/scene and repeated across noise trials; this is one geometric construction, not 16 independent obstacle placements. With four-percent dropout, the clean signed gate alarms on 15/16 baseline, 15/16 responsive and 16/16 dense lateral sequences. Thus a viewpoint change helps this case, but does not guarantee detection.

The body behind the column remains geometrically unseen in **16/16 sequences for every profile and both viewpoints**. A small sideways movement does not remove every occlusion. Clean static sources produce no residual alarms. The clean crossing case yields 15/16 baseline, 16/16 responsive and 16/16 dense stationary alarms after dropout.

## Scan-age sensitivity

The benchmark also reports the analytical free-tube radius `r − sqrt(3)*pose_bound − 0.8*scan_age` from the existing offline visibility model. This table is not an additional set of simulated independent trials, nor a full region-exclusion calculation. For a 0.25 m sphere, 0.06 m pose bound and 0.2 s-old scan, the radius is approximately **−0.0139 m**. This explains why denser rays alone cannot establish that free-space tube under those declared assumptions. The finite range allowance would also shorten usable ray segments. No uncertainty or guard bound was changed.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`, using new output filenames:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=$PWD \
.venv/bin/python scripts/benchmark_room_sensor_discrimination.py \
  --trials 16 --output /tmp/sensor-discrimination.json

PYTHONPATH=$PWD .venv/bin/python scripts/summarize_room_sensor_discrimination.py \
  --input /tmp/sensor-discrimination.json --output /tmp/sensor-discrimination-summary.json

MPLCONFIGDIR=/tmp/echorescue-mpl PYTHONPATH=$PWD \
.venv/bin/python scripts/plot_room_sensor_discrimination.py \
  --input /tmp/sensor-discrimination.json --output /tmp/sensor-discrimination.png
```

The recorded benchmark, complete per-trial rows, paired summaries, figure and verification logs are under `results/room-sensor-discrimination`. The benchmark records source hashes. Execution time is local offline throughput, not sensor/control latency. No new flight, native Gazebo mission, held-out navigation trial or PPO training is claimed.

## Tests and preservation

Focused tests: **4 passed**. They verify signed threshold boundaries and invalid-return rejection, baseline ray preservation, static geometry, physical occlusion/nonpenetration, real crossing returns, dense ray count and viewpoint displacement. Full suite: **730 passed, 1 unchanged historical failure in 78.06 s**. The failure remains `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified`; no test was hidden or changed to pass.

The application preservation audit found no unexpected changes and verified 135 release inputs. Direct checks preserved the working application's multi-drone default and old 20/20 static qualification. The new seal verifies 403 parent sources and the previous evidence chain. No model weights, mission guards, runtime defaults or application code were modified or promoted.

## Next useful step

Implement a small lateral observation manoeuvre as an untrusted planner proposal, admitted only when the unchanged independent guard can certify its full braking/return programme. Test on these known development missions and include the occluded-body case as a rejection control. Extra viewpoints must never retire a risk solely because later surface returns match the map. A complete timely search-and-return result is required before further PPO training or fresh held-out testing.
