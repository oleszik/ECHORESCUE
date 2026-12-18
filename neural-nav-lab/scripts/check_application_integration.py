"""Verify explicit integration edits without replacing the historical baseline."""
from pathlib import Path
import hashlib,json
from echorescue_nav.mission_audit import verify_frozen
root=Path('/home/oles/projects/ECHORESCUE');here=Path(__file__).resolve().parents[1];before=json.loads((here/'results/inventory/application_hashes_before.json').read_text());e=root/'artifacts/neural-navigation-integration';m=json.loads((e/'integration-manifest.json').read_text())
assert set(m['original_sha256'])=={'src/echorescue/cli.py','src/echorescue/dashboard.py','src/echorescue/dashboard_assets/index.html'}
assert m==json.loads((here/'application-integration/integration-manifest.json').read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
maintenance=m.get('maintenance_original_sha256',{})
if maintenance:
 assert set(maintenance)=={'src/echorescue/evidence_dwell.py','src/echorescue/sim_integration.py'}
 assert maintenance==json.loads((here/'application-integration/maintenance-original-sha256.json').read_text())
 assert all(sha(e/'maintenance-before'/n)==h==sha(here/'application-integration/maintenance-before'/n) for n,h in maintenance.items())
 assert all(h==before[n] for n,h in maintenance.items() if n in before)
expected=set(m['original_sha256'])|(set(maintenance)&set(before))
changed={n:(sha(root/n) if (root/n).is_file() else None) for n in before if not (root/n).is_file() or sha(root/n)!=before[n]};assert set(changed)==expected,changed
assert all(sha(e/'before'/n)==h==before[n] for n,h in m['original_sha256'].items())
assert all(sha(root/n)==h for n,h in m['installed_sha256'].items())
workspace=Path('/home/oles/Documents/ChatGPT/EchoRescue');w=json.loads((here/'results/inventory/workspace_originals.json').read_text());assert all(sha(workspace/n)==h for n,h in w.items())
f=verify_frozen();out=dict(original_files_checked=len(before),original_files_unchanged=len(before)-len(changed),intentional_edits=list(changed),exact_backups_verified=True,maintenance_files_checked=list(maintenance),original_workspace_files_unchanged=len(w),frozen_release_files_verified=len(f['source_sha256']),unexpected_changes=[])
(here/'results/application-integration-preservation.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
