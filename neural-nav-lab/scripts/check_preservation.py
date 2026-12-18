"""Compare pre-lab fingerprints, including the user's existing dirty files."""
import hashlib,json
from pathlib import Path
root=Path('/home/oles/projects/ECHORESCUE')
before=json.loads(Path('results/inventory/application_hashes_before.json').read_text())
changed=[p for p,h in before.items() if not (root/p).is_file() or hashlib.sha256((root/p).read_bytes()).hexdigest()!=h]
original=json.loads(Path('results/inventory/workspace_originals.json').read_text())
workspace=Path('/home/oles/Documents/ChatGPT/EchoRescue')
changed_workspace=[p for p,h in original.items() if hashlib.sha256((workspace/p).read_bytes()).hexdigest()!=h]
result=dict(application_files_checked=len(before),changed_original_application_files=changed,
            workspace_files_checked=len(original),changed_original_workspace_files=changed_workspace)
Path('results/preservation.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
assert not changed and not changed_workspace
