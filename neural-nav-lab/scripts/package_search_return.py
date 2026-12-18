"""Review/handoff addon; install over the separately retained navigation base."""
from pathlib import Path
import hashlib,json,tarfile,gzip,io
root=Path.cwd();v=json.loads((root/'experiments/search_return_2/verdict.json').read_text());assert v['status']=='passed_assigned_zone_mission_gates';files=[]
for name in ['echorescue_nav/search_return.py','scripts/search_return_mission.py','scripts/report_search_return.py','scripts/report_search_return_application.py','scripts/install_application_integration.py','scripts/update_application_integration.py','scripts/check_application_integration.py','tests/test_search_return.py','tests/test_search_return_boundary.py','SEARCH_RETURN_PROTOCOL_2.md','SEARCH_RETURN_RESULTS.md','results/search-return-evaluation.png','results/search-return-application-view.png']:files.append(root/name)
for name in ['experiments/search_return_2','experiments/search_return_1','application-integration']:
 files += [p for p in (root/name).rglob('*') if p.is_file() and not p.is_symlink() and '__pycache__' not in p.parts]
for p in (root/'runs/search_return').glob('*/mission-results.json'):
 if 'final2_' not in p.parent.name:
  files+=[p,p.parent/'mission-identity.json']
manifest={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(files))};out=root/'releases';out.mkdir(exist_ok=True);(out/'search-return-addon-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');archive=out/'echorescue-search-return-addon-1.tar.gz';seen={}
with archive.open('wb') as raw,gzip.GzipFile(filename='',mode='wb',fileobj=raw,mtime=0) as gz,tarfile.open(fileobj=gz,mode='w|') as t:
 for name,h in manifest.items():
  info=tarfile.TarInfo(name);info.mode=0o644
  if h in seen:info.type=tarfile.LNKTYPE;info.linkname=seen[h];t.addfile(info)
  else:data=(root/name).read_bytes();info.size=len(data);t.addfile(info,io.BytesIO(data));seen[h]=name
 data=json.dumps(manifest,indent=2).encode();info=tarfile.TarInfo('addon-manifest.json');info.size=len(data);t.addfile(info,io.BytesIO(data))
check=Path('/tmp/echorescue-search-return-addon');check.mkdir(exist_ok=True)
with tarfile.open(archive) as t:t.extractall(check,filter='data')
assert all(hashlib.sha256((check/n).read_bytes()).hexdigest()==h for n,h in manifest.items())
sha=hashlib.sha256(archive.read_bytes()).hexdigest();(out/'echorescue-search-return-addon-1.sha256').write_text(sha+'  '+archive.name+'\n');(out/'search-return-addon-verification.json').write_text(json.dumps(dict(sha256=sha,files=len(manifest),bytes=archive.stat().st_size,extracted_file_hashes_verified=True,requires='Separate Simulation Release 1.0 base and recorded ROS/Gazebo dependencies'),indent=2)+'\n');print(sha,len(manifest),archive.stat().st_size)
