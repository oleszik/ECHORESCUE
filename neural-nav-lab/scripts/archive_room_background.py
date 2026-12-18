"""Verify frozen identities and seal retained measured-background evidence."""
import hashlib
import json
from pathlib import Path
from echorescue_nav.mission_audit import verify_frozen

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    checked = {}
    for folder in ['room_provisional_development_2', 'room_background_development_1']:
        card = json.loads((Path('experiments') / folder / 'candidate.json').read_text())
        for name, expected in card['source_sha256'].items():
            assert sha(Path(name)) == expected, name
        checked[folder] = len(card['source_sha256'])
    for folder in sorted(Path('experiments').glob('room_background_perception*')):
        identity = json.loads((folder / 'identity.json').read_text())
        for name, expected in identity['source_sha256'].items():
            assert sha(folder / 'source_snapshot' / name) == expected, str(folder / name)
    release = verify_frozen()
    files = [Path('ROOM_BACKGROUND_RESULTS.md'), Path('scripts/report_room_background.py'), Path(__file__).relative_to(Path.cwd())]
    for folder in [Path('results/room-background'), *Path('experiments').glob('room_background*')]:
        files.extend(p for p in folder.rglob('*') if p.is_file()
                     and '__pycache__' not in p.parts
                     and p.name != 'evidence.json' and p.suffix != '.lock')
    target = Path('experiments/room_background_development_1/evidence.json')
    result = dict(status='development_only_not_qualified', frozen_sources_verified=checked,
                  frozen_release_inputs=len(release['source_sha256']),
                  model_sha256=release['model_sha256'],
                  sha256={str(p): sha(p) for p in sorted(set(files))})
    target.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(evidence_files=len(result['sha256']), frozen_sources_verified=checked,
                          frozen_release_inputs=result['frozen_release_inputs'])))

if __name__ == '__main__':
    main()
