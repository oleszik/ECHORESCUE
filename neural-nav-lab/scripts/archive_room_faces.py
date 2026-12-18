"""Verify preserved candidates and seal face-association development evidence."""
import hashlib
import json
from pathlib import Path
from echorescue_nav.mission_audit import verify_frozen

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def verify(root, hashes):
    for name, expected in hashes.items():
        assert sha(root/name)==expected, str(root/name)

def main():
    checked={}
    for folder in ['room_provisional_development_2','room_background_development_1','room_faces_development_1']:
        card=json.loads((Path('experiments')/folder/'candidate.json').read_text())
        verify(Path('.'),card['source_sha256']);checked[folder]=len(card['source_sha256'])
    previous=json.loads(Path('experiments/room_background_development_1/evidence.json').read_text())
    verify(Path('.'),previous['sha256'])
    for folder in sorted(Path('experiments').glob('room_faces_perception*')):
        identity=json.loads((folder/'identity.json').read_text())
        verify(folder/'source_snapshot',identity['source_sha256'])
    release=verify_frozen()
    paths=[Path('ROOM_FACES_RESULTS.md'),Path(__file__).relative_to(Path.cwd())]
    for folder in [Path('results/room-faces'),*Path('experiments').glob('room_faces*')]:
        paths.extend(p for p in folder.rglob('*') if p.is_file()
                     and '__pycache__' not in p.parts and p.suffix!='.lock'
                     and p.name!='evidence.json' and 'gz_home' not in p.parts
                     and 'ros_logs' not in p.parts)
    result=dict(status='development_only_not_qualified',frozen_sources_verified=checked,
                previous_evidence_files_verified=len(previous['sha256']),
                frozen_release_inputs=len(release['source_sha256']),model_sha256=release['model_sha256'],
                sha256={str(p):sha(p) for p in sorted(set(paths))})
    Path('experiments/room_faces_development_1/evidence.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='sha256'}|dict(evidence_files=len(result['sha256']))))

if __name__=='__main__':main()
