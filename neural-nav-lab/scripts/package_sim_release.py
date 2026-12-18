"""Create a portable, hash-verified local release without environments or runtime logs."""
import gzip,hashlib,json,tarfile,io,sys,subprocess
from pathlib import Path
from echorescue_nav.qualified_model import selected_card
root=Path.cwd();selected_card(root);out=root/'releases';out.mkdir(exist_ok=True)
files=[]
for folder in ['echorescue_nav','scripts','tests','models','benchmarks','experiments/simulation_release_1']:
 files += [p for p in (root/folder).rglob('*') if p.is_file() and not p.is_symlink() and '__pycache__' not in p.parts]
files+=list(root.glob('*.md'))
files += [p for p in (root/'results/inventory').rglob('*') if p.is_file() and not p.is_symlink()]
files += [root/'results/preservation.json']
files += [root/n for n in ['pyproject.toml','requirements.lock.txt','.gitignore','gui_cutaway/build/libEchoRescueCutaway.so']]
files += [p for p in (root/'gui_cutaway').iterdir() if p.is_file()]
files += [p for p in (root/'results').glob('simulation-release-1*') if p.is_file()]
manifest={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(files))}
(out/'manifest.json').write_text(json.dumps(manifest,indent=2,sort_keys=True)+'\n')
archive=out/'echorescue-navigation-sim-1.0.tar.gz';seen={}
with archive.open('wb') as raw,gzip.GzipFile(filename='',mode='wb',fileobj=raw,mtime=0) as gz,tarfile.open(fileobj=gz,mode='w|') as t:
 for name,h in manifest.items():
  p=root/name;info=tarfile.TarInfo(name);info.mode=0o644;info.mtime=0
  if h in seen:info.type=tarfile.LNKTYPE;info.linkname=seen[h];t.addfile(info)
  else:info.size=p.stat().st_size;t.addfile(info,io.BytesIO(p.read_bytes()));seen[h]=name
 data=(out/'manifest.json').read_bytes();info=tarfile.TarInfo('release-manifest.json');info.size=len(data);t.addfile(info,io.BytesIO(data))
sha=hashlib.sha256(archive.read_bytes()).hexdigest();(out/'echorescue-navigation-sim-1.0.sha256').write_text(sha+'  '+archive.name+'\n')
check=Path('/tmp/echorescue-sim-release1-extracted');check.mkdir(exist_ok=True)
with tarfile.open(archive) as t:t.extractall(check,filter='data')
assert all(hashlib.sha256((check/n).read_bytes()).hexdigest()==h for n,h in manifest.items())
subprocess.run([sys.executable,'-c','from echorescue_nav.qualified_model import selected_card; print(selected_card()[1]["status"])'],cwd=check,env={**__import__('os').environ,'PYTHONPATH':str(check)},check=True)
result=dict(archive=str(archive),sha256=sha,files=len(manifest),bytes=archive.stat().st_size,extraction_hashes_verified=True,extracted_selection_verified=True)
(out/'verification.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
