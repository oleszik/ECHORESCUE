"""Seal both frozen face-association variants and their raw evidence."""
import json
from pathlib import Path
import archive_room_faces as archive

if __name__=='__main__':
    archive.main()
    root=Path('experiments/room_faces_development_1/evidence.json')
    result=json.loads(root.read_text())
    strict=json.loads(Path('experiments/room_faces_strict_development_1/candidate.json').read_text())
    archive.verify(Path('.'),strict['source_sha256'])
    result['frozen_sources_verified']['room_faces_strict_development_1']=len(strict['source_sha256'])
    for folder in Path('experiments').glob('room_faces_strict_perception*'):
        identity=json.loads((folder/'identity.json').read_text())
        archive.verify(folder/'source_snapshot',identity['source_sha256'])
    helper=Path(__file__).relative_to(Path.cwd())
    result['sha256'][str(helper)]=archive.sha(helper)
    root.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(final_evidence_files=len(result['sha256']),frozen_sources_verified=result['frozen_sources_verified'])))
