"""Record authorized edits to existing files without replacing older baselines."""
from pathlib import Path
import hashlib,json,shutil
here=Path(__file__).resolve().parents[1];root=Path('/home/oles/projects/ECHORESCUE');base=here/'application-integration';e=root/'artifacts/neural-navigation-integration';path=e/'integration-manifest.json';m=json.loads(path.read_text());hashes=json.loads((base/'maintenance-original-sha256.json').read_text());assert 'maintenance_original_sha256' not in m
for n,h in hashes.items():
 assert hashlib.sha256((root/n).read_bytes()).hexdigest()==h
 assert hashlib.sha256((base/'maintenance-before'/n).read_bytes()).hexdigest()==h
 assert n not in m['installed_sha256']
 q=e/'maintenance-before'/n;q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/n,q);m['installed_sha256'][n]=h
m['maintenance_original_sha256']=hashes;path.write_text(json.dumps(m,indent=2)+'\n');(base/'integration-manifest.json').write_text(json.dumps(m,indent=2)+'\n');print('Registered two reviewed type-check fixes with exact backups')
