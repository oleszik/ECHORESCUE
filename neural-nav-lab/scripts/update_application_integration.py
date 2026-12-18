"""Apply reviewed follow-ups only when installed integration files still match."""
from pathlib import Path
import hashlib,json,shutil
source=Path(__file__).resolve().parents[1]/'application-integration';root=Path('/home/oles/projects/ECHORESCUE');manifest=root/'artifacts/neural-navigation-integration/integration-manifest.json';m=json.loads(manifest.read_text())
for n,h in m['installed_sha256'].items():
 if hashlib.sha256((root/n).read_bytes()).hexdigest()!=h:raise RuntimeError('Application changed during integration: '+n)
for p in (source/'overlay').rglob('*'):
 if not p.is_file() or '__pycache__' in p.parts:continue
 n=str(p.relative_to(source/'overlay'))
 if n not in m['installed_sha256']:
  if (root/n).exists():raise RuntimeError('Refusing to overwrite unrecorded app file: '+n)
  (root/n).parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,root/n);m['installed_sha256'][n]=hashlib.sha256((root/n).read_bytes()).hexdigest();m['new_files'].append(n)
for n in m['installed_sha256']:
 p=source/'overlay'/n;q=root/n
 if p.read_bytes()!=q.read_bytes():shutil.copy2(p,q)
 m['installed_sha256'][n]=hashlib.sha256(q.read_bytes()).hexdigest()
manifest.write_text(json.dumps(m,indent=2)+'\n');(source/'integration-manifest.json').write_text(json.dumps(m,indent=2)+'\n');print('Integration follow-ups installed; original backups unchanged')
