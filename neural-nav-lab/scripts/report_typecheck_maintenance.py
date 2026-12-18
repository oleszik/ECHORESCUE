"""Record the resolved local quality gate and preserve exact pre-edit sources."""
from pathlib import Path
import hashlib,json,shutil,difflib
from echorescue_nav.mission_audit import verify_frozen
here=Path(__file__).resolve().parents[1];root=Path('/home/oles/projects/ECHORESCUE');dest=here/'results/typecheck-maintenance';dest.mkdir(exist_ok=True)
for src,name in [('/tmp/typecheck-maintenance-mypy.txt','mypy.txt'),('/tmp/typecheck-maintenance-fresh-mypy.txt','mypy-no-incremental.txt'),('/tmp/typecheck-maintenance-targeted.txt','affected-tests.txt'),('/tmp/typecheck-maintenance-full-tests.txt','full-tests.txt'),('/tmp/typecheck-maintenance-compile.txt','compile.txt')]:shutil.copy2(src,dest/name)
assert 'Success: no issues found in 64 source files' in (dest/'mypy.txt').read_text();assert 'Success: no issues found in 64 source files' in (dest/'mypy-no-incremental.txt').read_text();assert '26 passed' in (dest/'affected-tests.txt').read_text();assert '778 passed, 2 skipped' in (dest/'full-tests.txt').read_text();assert not (dest/'compile.txt').read_text()
base=here/'application-integration';m=json.loads((base/'integration-manifest.json').read_text());before=m['maintenance_original_sha256'];diff=[]
for n,h in before.items():
 p=base/'maintenance-before'/n;assert hashlib.sha256(p.read_bytes()).hexdigest()==h;assert hashlib.sha256((root/n).read_bytes()).hexdigest()==m['installed_sha256'][n];diff.extend(difflib.unified_diff(p.read_text().splitlines(keepends=True),(root/n).read_text().splitlines(keepends=True),fromfile='before/'+n,tofile='after/'+n))
(dest/'typecheck.patch').write_text(''.join(diff));f=verify_frozen();protocol=json.loads((here/'experiments/search_return_2/protocol.json').read_text());assert all(hashlib.sha256((here/n).read_bytes()).hexdigest()==h for n,h in protocol['source_sha256'].items())
summary=dict(typecheck_errors_remaining=0,source_files_checked=64,fresh_uncached_typecheck=True,affected_tests_passed=26,application_tests_passed=778,skipped=2,compile_check='passed',changed_application_files=list(before),exact_pre_edit_backups_verified=True,navigation_frozen_files_verified=len(f['source_sha256']),mission_frozen_files_verified=len(protocol['source_sha256']),model_sha256=f['model_sha256']);(dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(dest/'sha256.json').write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in dest.iterdir() if p.is_file() and p.name!='sha256.json'},indent=2)+'\n')
(here/'TYPECHECK_MAINTENANCE_RESULTS.md').write_text('''# Application type-check maintenance — 2026-11-28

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
''')
p=here/'DASHBOARD_CONTROLS_RESULTS.md';s=p.read_text();note='> Update 2026-11-28: the eight type-check errors described below are resolved; see [verified maintenance results](TYPECHECK_MAINTENANCE_RESULTS.md).\n\n'
if not s.startswith(note):p.write_text(note+s)
diff=[]
for p in sorted((base/'overlay').rglob('*')):
 if not p.is_file() or '__pycache__' in p.parts:continue
 n=str(p.relative_to(base/'overlay'));q=base/'maintenance-before'/n
 if not q.exists():q=base/'before'/n
 old=q.read_text().splitlines(keepends=True) if q.exists() else []
 diff.extend(difflib.unified_diff(old,p.read_text().splitlines(keepends=True),fromfile='before/'+n,tofile='after/'+n))
(base/'application.patch').write_text(''.join(diff));print(json.dumps(summary,indent=2))
