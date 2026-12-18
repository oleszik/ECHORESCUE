"""Install the qualified lab into its existing isolated repository namespace.

Original fingerprints and exact backups of reviewed application edits are verified before and after installation.
The manifest covers immutable code, documentation, models and bundled evidence;
mutable runtime logs are copied separately and are not integrity inputs.
"""
import argparse,hashlib,json,shutil,subprocess,sys
from pathlib import Path
from echorescue_nav.robust_artifacts import verify_candidate

source=Path(__file__).resolve().parents[1]
target=Path('/home/oles/projects/ECHORESCUE/projects/neural_navigation')
p=argparse.ArgumentParser();p.add_argument('--check-only',action='store_true');p.add_argument('--model-dir',default='models/planner_ppo_v6_measured');args=p.parse_args()
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def verify_manifest():
    manifest=json.loads((target/'artifact_manifest.json').read_text())
    wrong=[name for name,expected in manifest.items() if not (target/name).is_file() or sha(target/name)!=expected]
    if wrong:raise RuntimeError('Installed artifact mismatch: '+', '.join(wrong[:10]))
    return len(manifest)
if args.check_only:
    print(json.dumps(dict(verified_files=verify_manifest())));raise SystemExit(0)
card=json.loads((source/args.model_dir/'candidate.json').read_text())
if card['status'] not in ['passed_cpu_and_native_dynamic_gates','passed_cpu_and_native_stress_gates','passed_cpu_and_native_reveal_gates','passed_cpu_and_native_continuous_gates','passed_cpu_and_native_outage_gates','passed_cpu_and_native_expanded_evasive_gates','passed_simulation_release_gates']:raise RuntimeError('Selected candidate is not qualified')
verify_candidate(source/args.model_dir/'model.zip')
preservation_script='scripts/check_application_integration.py' if (target.parents[1]/'artifacts/neural-navigation-integration/integration-manifest.json').exists() else 'scripts/check_preservation.py'
subprocess.run([sys.executable,preservation_script],cwd=source,check=True)
target.mkdir(parents=True,exist_ok=True)
immutable=[]
for folder in ['echorescue_nav','scripts','tests','models','benchmarks','experiments','releases','application-integration']:
    immutable += [x for x in (source/folder).rglob('*') if x.is_file() and '__pycache__' not in x.parts and not x.is_symlink()]
immutable += list(source.glob('*.md'))
immutable += [source/name for name in ['pyproject.toml','requirements.lock.txt','.gitignore']]
immutable += [x for x in (source/'gui_cutaway').iterdir() if x.is_file()]
immutable += [source/'gui_cutaway/build/libEchoRescueCutaway.so']
immutable += [x for x in (source/'gui_mission_view').iterdir() if x.is_file()]
immutable += [source/'gui_mission_view/build/libEchoMissionView.so']
manifest={}
for origin in sorted(set(immutable)):
    relative=origin.relative_to(source);destination=target/relative
    if not destination.resolve().is_relative_to(target.resolve()):raise RuntimeError('Destination leaves lab namespace: '+str(relative))
    destination.parent.mkdir(parents=True,exist_ok=True);expected=sha(origin)
    if not destination.is_file() or sha(destination)!=expected:shutil.copy2(origin,destination)
    manifest[str(relative)]=expected
ignore=shutil.ignore_patterns('__pycache__','*.lock','*_live','gz_home','ros_logs','obstructed_demo','tensorboard.log')
def copy_runtime(origin,destination):
    if Path(destination).exists() and Path(origin).samefile(destination):return str(destination)
    return shutil.copy2(origin,destination)
for folder in ['runs','results']:
    shutil.copytree(source/folder,target/folder,dirs_exist_ok=True,ignore=ignore,copy_function=copy_runtime)
(target/'artifact_manifest.json').write_text(json.dumps(manifest,indent=2,sort_keys=True)+'\n')
count=verify_manifest()
for name,expected in card['source_sha256'].items():
    if sha(target/name)!=expected:raise RuntimeError('Installed frozen source mismatch: '+name)
subprocess.run([sys.executable,preservation_script],cwd=source,check=True)
reviewed={}
if preservation_script.endswith('check_application_integration.py'):
    change_record=json.loads((source/'application-integration/integration-manifest.json').read_text())
    reviewed={**change_record['original_sha256'],**change_record.get('maintenance_original_sha256',{})}
result=dict(verified_immutable_files=count,source=str(source),installed=str(target),qualified_model_sha256=card['model_sha256'],original_application_preserved=True,preservation_verifier=preservation_script,intentional_application_edits=reviewed,preservation_mode='Exact backups and reviewed edits; no baseline replacement')
(source/'results/deployment.json').write_text(json.dumps(result,indent=2)+'\n');shutil.copy2(source/'results/deployment.json',target/'results/deployment.json');print(json.dumps(result,indent=2))
