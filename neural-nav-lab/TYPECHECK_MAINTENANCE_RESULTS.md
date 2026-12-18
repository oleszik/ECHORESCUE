# Application type-check maintenance — 2026-11-28

All eight previously reported local type errors are resolved. No type-check flags were relaxed and no global ignores were added.

- `evidence_dwell.py`: annotate config, runtime, frontier assignments, position results, counters and recorded decisions. The offline experiment's decisions, limits and energy rules are unchanged.
- `sim_integration.py`: use the equivalent lazy dynamic from-import at the optional, untyped MAVLink boundary, removing the environment-dependent ignore. Existing mock telemetry tests pass; the installed package was also imported without opening a connection.

## Actual verification

- `mypy src`: **success, all 64 source files**.
- `mypy --no-incremental src`: **success, all 64 source files**.
- Affected dwell and simulator-integration tests: **26 passed**.
- Full application suite: **778 passed, 2 skipped**.
- Repository quality workflow's `compileall -q src tests`: passed.
- The navigation controller's 135 frozen files, mission executive's 4 frozen files and policy checksum are unchanged.

Exact pre-edit copies of both files are retained under `application-integration/maintenance-before` and the application's `artifacts/neural-navigation-integration/maintenance-before`. The original application fingerprint baseline was not replaced. The original integration's three reviewed edits remain separate; this maintenance adds two specifically backed-up edits. `evidence_dwell.py` was outside the original tracked-file fingerprint inventory, so it is verified against its separately captured pre-maintenance hash.

[Exact logs and summary](results/typecheck-maintenance/summary.json) · [Small reviewable patch](results/typecheck-maintenance/typecheck.patch)

## Reproduce

From `/home/oles/projects/ECHORESCUE`:

```bash
PYTHONPATH=src .venv-ros2/bin/python -m mypy src
PYTHONPATH=src .venv-ros2/bin/python -m mypy --no-incremental src
scripts/run_offline_tests.sh tests/test_evidence_dwell.py tests/test_sim_integration.py -q
scripts/run_offline_tests.sh tests -q
.venv-ros2/bin/python -m compileall -q src tests
```

The earlier controls report's eight-error limitation is now historical. Dashboard mission controls, qualified model weights and original navigation/mission benchmark verdicts remain unchanged. No dependencies, training or vehicle connections were needed.

Next: run and save a complete native Gazebo mission from the dashboard as a reproducible user-facing demo. Additional training is not required for the current scope.
