# Source-consistent body and motion regions — 5 December 2026

**Outcome: source-conditioned geometric checks implemented and executed offline.** The two recorded blocking sources exclude the lab's fixed large-occupant template under the declared assumptions. Thin-body explanations remain compatible. This is not a general static/noise classification, a qualified detector or a new successful navigation model. No flight guard, model weight, application default, unknown-motion bound or clearance threshold changed.

## Implementation

`room_source_consistency.py` tests a **fixed axis-aligned rigid box**. A possible body must explain at least one original owned return, fit the known world, avoid mapped static solids and not contradict any valid measured free segment in the original full scan. This deliberately permits mixed static/body source patches; requiring a body to explain every patch point could wrongly reject a partially observed obstacle.

Original source rays and ranges must be found exactly in a saved full scan at the same timestamp. A later or nearby patch cannot replace them. The canonical source origin comes from its original map-registration record. The original source scan, not later clean surface returns, supplies the constraints.

For each owned ray, the measured range interval and origin-error box define a conservative initial centre box expanded by the body half-dimensions. The union covers possible source explanations. A branch-and-bound partition can exclude a whole centre cell only when:

- every allowed body centre in that cell penetrates a mapped solid; or
- a measured free ray must intersect the body for every centre in the cell and every allowed origin translation.

The second rule uses the intersection of all possible body boxes: the nominal body is eroded by centre-cell extent and pose uncertainty. Measured free segments stop before the return by the declared range allowance. Max-range/dropout values supply no free-space certificate. A separate replay verifier recomputes root bounds, every binary partition and each exclusion rule. It uses shared geometry primitives, not an independently implemented formal proof system. Corner tests cross-check mandatory-ray leaves using direct ray casts.

A successful centre witness explains at least one owned return and violates none of the tested free/static constraints. It is a **partial source explanation**, not a constructed complete scene or proof that this actor actually exists. Failure to find a witness never proves absence. Minimum-cell limits, node-budget exhaustion and failure to find a map/free-space-compatible common origin translation all remain unresolved.

Surviving centre cells form an overlapping **outer cover**, not a set of independently identified objects. The cover propagates with unchanged **0.8 m/s** motion bounds, expanding each coordinate conservatively and clipping only to body/world fit. It ignores path obstacles and thus can include impossible paths. This cannot underbound speed by assuming the observed actor's slower trajectory.

## Declared assumptions and shapes

| Template | Full dimensions |
|---|---|
| Lab occupant | 0.50 × 0.50 × 2.60 m |
| Thin obstacle | 0.03 × 0.02 × 0.20 m |

The first matches the configured moving-room occupants. The second matches the earlier thin between-beam obstacle. These two shapes are **not an exhaustive model of unknown obstacles**. Orientation/deformation and arbitrary dimensions are outside the fixed-template exclusion result. Unknown shape remains unresolved even when one or both templates are excluded.

The diagnostic assumes an exact declared static map, known ray directions, ±0.06 m origin error per coordinate and ±0.10 m range error. The simulator's Gaussian noise is unbounded, and these bounds are not independently certified. The map/free compatibility check finds a common origin translation that avoids contradicting the tested static/free constraints; it does not prove complete scan/world consistency. Runtime retirement is explicitly disabled in every result.

## Actual recorded-source results

The prior responsive-probe comparison capture contains two unique selected sources: the retained 0.4-second source and the terminal 7.3-second source. All original source rays were recovered from their full scans.

| Source stamp | Owned returns | Large-template result | Certificate nodes | Search time | Thin-template result |
|---|---:|---|---:|---:|---|
| 0.4 s | 9 | excluded; replay verified | 499 | 91.8 ms | compatible explanation; unresolved cover |
| 7.3 s | 40 | excluded; replay verified | 2,020 | 199.3 ms | compatible explanation; unresolved cover |

The thin-template searches retained 1,943 and 1,903 centre cells, respectively, and concrete partial explanations. Search times were 848.9 and 778.3 ms. Their nominal 4,000-node budget ended with 4,001/4,002 nodes because a final binary split may add two children; the results remain unresolved, not excluded.

Both large-template exclusions are supported by complete cell partitions and recomputed geometric rules. They say only that the specified rigid body cannot explain these sources under the assumed bounds. **They do not establish that the returns are noise or that no thin object exists.** The new source covers are tighter and more physically constrained than the earlier full-height motion proxy, but no cover was substituted into the flight forecast.

These are offline search timings, excluding certificate replay and flight control. One large-template search alone already exceeds the 100 ms control budget. No runtime or navigation improvement is claimed.

## Positive controls and bounded-noise validation

The benchmark includes a static wall, a visible large body, the thin source that later moves between beams, and a large body that later becomes hidden behind a mapped column. Ground-truth centres are confined to scene generation and evaluation; they are never passed to the fitter.

- The static-wall source excludes the large template but retains thin alternatives.
- The actual thin-obstacle source also excludes the **wrong large template**, while retaining the correct thin template and its propagated actual position. This is why a large-template exclusion must not clear a general risk.
- The visible large body is retained, with a compatible source explanation.
- The large body that becomes occluded remains in the propagated cover after moving 1.6 m over 4 s. Clean later surface returns do not erase it.
- All fixed-template exclusions in these controls passed certificate replay.

Twelve initial and 48 separately seeded validation cases add bounded range noise (uniform ±0.025 m), pose displacement (uniform ±0.04 m) and 4% dropouts. The source and test code were frozen before validation seed `2026120502`. All **60/60** cases had valid owned source returns. There were **zero false matching-template exclusions and zero lost evaluator body positions** after 0.3 s propagation at the unchanged 0.8 m/s bound. The solver returned unresolved covers in all 60; this is conservative retention, not complete source reconstruction. The sample is not a universal error guarantee and does not validate unbounded Gaussian tails.

No new mission, Gazebo flight, PPO training or held-out flight/world seed was used. Re-running unchanged failing flights would not validate this offline model. Existing mission qualification remains unchanged.

## Tests and preservation

New focused suite: **9 passed**. It covers real-body retention, partition-verified exclusion, thin/unknown-shape preservation, budget exhaustion, propagated true-position containment, inconsistent map/free data, exact source ownership, pinned error assumptions and direct ray-cast checks at translation/cell corners.

Full suite: **702 passed, 1 failed in 79.08 s**. The sole failure remains the historical `tests/test_room_background_geometry.py::test_startup_with_object_owned_structural_surface_stays_certified` assertion for the rejected geometry-background profile. No prior tests were edited, skipped or marked expected-failure.

Earlier frozen source and evidence manifests remain unchanged. The application preservation audit was rerun; no experimental code or model was promoted over the working application.

## Reproduction

Run from `/home/oles/Documents/ChatGPT/EchoRescue/neural-nav-lab`:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD"
.venv/bin/python -m pytest -q tests/test_room_source_consistency.py
.venv/bin/python scripts/analyze_room_source_consistency.py \
  --results results/room-probe-visibility/responsive-capture/mission-results.json \
  --maps experiments/room_static_maps_1/manifest.json \
  --maps-sha256 da5f42733430219576516226b1f51bef0dd2d7f32cb65824e2dc2ba3cc1fb0be \
  --max-nodes 4000 --output /tmp/echorescue-source-consistency.json
.venv/bin/python scripts/benchmark_room_source_consistency.py \
  --seed 2026120501 --random-cases 12 --output /tmp/echorescue-source-controls
.venv/bin/python scripts/benchmark_room_source_consistency.py \
  --seed 2026120502 --random-cases 48 --output /tmp/echorescue-source-validation
```

Use fresh files/directories. Raw source results include complete exclusion trees, compatible centre witnesses and surviving/propagated covers in `results/room-source-consistency/recorded-comparison.json`. Control results and source fingerprints are under `experiments/room_source_consistency_benchmark_{1,2}`; the pre-validation protocol is under `experiments/room_source_consistency_validation_1`.

## Next useful work

Replay the surviving shape-conditioned covers through a **separately labelled shadow forecast** to measure whether they improve refuge admission while retaining compatible thin-body risks, raw collision points and the 0.8 m/s bound. Keep general unknown-shape mode unchanged. This tests whether the new information helps navigation before optimizing or enabling an expensive runtime solver. Any eventual shape-library operating envelope and measurement-error budget must be explicit; fixed-template exclusion alone must never become general uncertainty retirement.
