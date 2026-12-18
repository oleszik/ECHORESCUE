"""Verify previous trials, frozen policy and prototype identities; seal evidence."""
import hashlib,json
from pathlib import Path
from echorescue_nav.mission_audit import verify_frozen
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify(root,items):
    for n,h in items.items():assert sha(root/n)==h,str(root/n)
if __name__=='__main__':
    previous=json.loads(Path('experiments/room_fast_development_1/evidence.json').read_text());verify(Path('.'),previous['sha256'])
    counts={}
    for name in ['room_fast_development_1','room_view_development_1']:
        c=json.loads((Path('experiments')/name/'candidate.json').read_text());verify(Path('.'),c['source_sha256']);counts[name]=len(c['source_sha256'])
    for name in ['development-cpu-0','development-cpu-1']:
        root=Path('results/room-view')/name;identity=json.loads((root/'mission-identity.json').read_text());snapshot=root/'source_snapshot'
        for key,path in [('view_navigation_sha256','echorescue_nav/room_view_navigation.py'),('executive_sha256','echorescue_nav/room_view.py'),('runner_sha256','scripts/room_view_mission.py')]:assert sha(snapshot/path)==identity[key],str(snapshot/path)
    release=verify_frozen();files=[Path('ROOM_VIEW_RESULTS.md'),Path(__file__).relative_to(Path.cwd()),Path('scripts/analyze_view_feasibility.py'),Path('scripts/ablate_view_risks.py'),Path('tests/test_view_feasibility_bound.py')]
    for folder in [Path('experiments/room_view_development_1'),Path('results/room-view')]:
        files.extend(p for p in folder.rglob('*') if p.is_file() and p.suffix!='.lock' and p.name!='evidence.json' and '__pycache__' not in p.parts and 'gz_home' not in p.parts and 'ros_logs' not in p.parts)
    result=dict(status='development_only_not_qualified',source_inputs_verified=counts,previous_evidence_verified=len(previous['sha256']),frozen_release_inputs=len(release['source_sha256']),model_sha256=release['model_sha256'],sha256={str(p):sha(p) for p in sorted(set(files))})
    Path('experiments/room_view_development_1/evidence.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='sha256'}|dict(evidence_files=len(result['sha256']))))
