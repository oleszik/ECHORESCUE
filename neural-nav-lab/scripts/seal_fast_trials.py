"""Verify preserved trials and seal clustering-acceleration evidence."""
import hashlib,json
from pathlib import Path
from echorescue_nav.mission_audit import verify_frozen
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify(root,items):
    for n,h in items.items():assert sha(root/n)==h,str(root/n)
if __name__=='__main__':
    previous=json.loads(Path('experiments/room_pause_development_1/evidence.json').read_text());verify(Path('.'),previous['sha256'])
    counts={}
    for name in ['room_pause_development_1','room_fast_development_1']:
        c=json.loads((Path('experiments')/name/'candidate.json').read_text());verify(Path('.'),c['source_sha256']);counts[name]=len(c['source_sha256'])
    for folder in Path('experiments').glob('room_fast_equivalence*'):
        identity=json.loads((folder/'identity.json').read_text());verify(folder/'source_snapshot',identity['source_sha256'])
    release=verify_frozen();files=[Path('ROOM_FAST_RESULTS.md'),Path(__file__).relative_to(Path.cwd()),Path('scripts/compare_room_fast_missions.py')]
    for folder in [Path('experiments/room_fast_development_1'),*Path('experiments').glob('room_fast_equivalence*'),Path('results/room-fast')]:
        files.extend(p for p in folder.rglob('*') if p.is_file() and p.suffix!='.lock' and p.name!='evidence.json' and '__pycache__' not in p.parts and 'gz_home' not in p.parts and 'ros_logs' not in p.parts)
    result=dict(status='development_only_not_qualified',source_inputs_verified=counts,previous_evidence_verified=len(previous['sha256']),frozen_release_inputs=len(release['source_sha256']),model_sha256=release['model_sha256'],sha256={str(p):sha(p) for p in sorted(set(files))})
    Path('experiments/room_fast_development_1/evidence.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='sha256'}|dict(evidence_files=len(result['sha256']))))
