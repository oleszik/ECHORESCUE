"""Install the small reviewed app overlay, retaining exact pre-integration files."""
from pathlib import Path
import hashlib,json,shutil,difflib
source=Path(__file__).resolve().parents[1]/'application-integration';target=Path('/home/oles/projects/ECHORESCUE');before=json.loads((source/'original_sha256.json').read_text());evidence=target/'artifacts/neural-navigation-integration'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for n,h in before.items():
 if sha(target/n)!=h:raise RuntimeError('Application changed since snapshot: '+n)
manifest={'original_sha256':before,'installed_sha256':{},'new_files':[]};diff=[]
for p in sorted((source/'overlay').rglob('*')):
 if not p.is_file():continue
 n=str(p.relative_to(source/'overlay'));q=target/n
 if n not in before and q.exists():raise RuntimeError('Refusing to overwrite unrecorded app file: '+n)
 if n in before:
  b=evidence/'before'/n;b.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(q,b);old=q.read_text().splitlines(keepends=True)
 else:manifest['new_files'].append(n);old=[]
 diff.extend(difflib.unified_diff(old,p.read_text().splitlines(keepends=True),fromfile='before/'+n,tofile='after/'+n))
 q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q);manifest['installed_sha256'][n]=sha(q)
evidence.mkdir(parents=True,exist_ok=True);(evidence/'integration-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');(source/'integration-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');(source/'application.patch').write_text(''.join(diff));print(json.dumps(manifest,indent=2))
