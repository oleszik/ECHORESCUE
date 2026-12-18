"""Local, resumable v6 dynamic-obstacle qualification. Never selects against final holdout results."""
import os,time,json,subprocess,hashlib,shutil,concurrent.futures
from pathlib import Path
from echorescue_nav.dynamic_scenes import FAMILIES
from echorescue_nav.training import atomic_json
ROOT=Path('runs/dynamic_v6_gap');PY=str(Path('.venv/bin/python').absolute())

def run(command,log,partition=None):
    env=os.environ.copy();env['PYTHONPATH']=str(Path.cwd())+':'+env.get('PYTHONPATH','');env['LP_NUM_THREADS']='2';env['OMP_NUM_THREADS']='1'
    if partition:env['GZ_PARTITION']=partition
    with Path(log).open('a') as h:
        p=subprocess.run([PY,*command],stdout=h,stderr=subprocess.STDOUT,env=env)
    if p.returncode:raise RuntimeError(f'{command[0]} failed ({p.returncode}); inspect {log}')

def stage(value,**extra):
    atomic_json(ROOT/'campaign_status.json',dict(stage=value,time=time.time(),**extra));print(value,extra,flush=True)

def main():
    ROOT.mkdir(parents=True,exist_ok=True)
    manifest=ROOT/'development_source_sha256.json'
    if manifest.exists():
        for name,expected in json.loads(manifest.read_text()).items():
            assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==expected,'Development controller changed; use a fresh campaign directory'
    stage('waiting_for_training')
    while not all((Path('runs/dynamic_v6')/f'seed{s}/training.json').exists() for s in range(3)):time.sleep(5)
    probe=json.loads((Path('runs/dynamic_v6/contact_probe/results.json')).read_text());assert probe['native_contact_received'],'Native contact probe failed'
    while not Path('runs/dynamic_v6/gap_native_pilot/results.json').exists() or len(json.loads(Path('runs/dynamic_v6/gap_native_pilot/results.json').read_text()))<4:time.sleep(5)
    pilot=json.loads((Path('runs/dynamic_v6/gap_native_pilot/results.json')).read_text());assert len(pilot)==4 and all(x['success'] and not x['collision'] for x in pilot),'Dynamic native development pilot not passed'
    stage('development_selection')
    def dev(s):
        model=Path('models/planner_ppo_v5/model.zip') if s==3 else Path('runs/dynamic_v6')/f'seed{s}/checkpoint_000000294912.zip'
        run(['scripts/eval_dynamic.py','--profile','gap','--model',str(model),'--count','25','--seed','3011000000','--out',str(ROOT/f'dev_seed{s}.json')],ROOT/f'dev_seed{s}.log')
        data=json.loads((ROOT/f'dev_seed{s}.json').read_text());rows=data['rows']
        return dict(seed=s,label='preserved V5 weights' if s==3 else 'V6 fine-tune',model_steps=262144 if s==3 else 294912,model=str(model),goals=sum(x['success'] for x in rows),collisions=sum(x['collision'] for x in rows),mean_steps=sum(x['steps'] for x in rows)/len(rows),episodes=len(rows))
    with concurrent.futures.ThreadPoolExecutor(3) as pool:scores=list(pool.map(dev,range(4)))
    scores.sort(key=lambda x:(-x['goals'],x['collisions'],x['mean_steps'],x['seed']));best=scores[0]
    atomic_json(ROOT/'selection.json',dict(scores=scores,selected=best))
    if best['goals']<95 or best['collisions']:stage('development_gate_failed',scores=scores);return
    from echorescue_nav.robust_artifacts import verify_candidate
    if Path('models/planner_ppo_v6_gap/candidate.json').exists():verify_candidate('models/planner_ppo_v6_gap/model.zip')
    bundle=Path('models/planner_ppo_v6_gap');bundle.mkdir(parents=True,exist_ok=True);shutil.copy2(best['model'],bundle/'model.zip')
    model_sha=hashlib.sha256((bundle/'model.zip').read_bytes()).hexdigest()
    protocol=json.loads((ROOT/'protocol.json').read_text());source_sha={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path('echorescue_nav')/name for name in ['dynamic_gap_tracking.py','dynamic_gap_env.py','dynamic_structure.py','dynamic_scenes.py','dynamic_sensing.py','dynamic_env.py','dynamic_native.py','robust_sensing.py','robust_env.py','robust_native.py','generalization.py','detour_scenes.py','mapping.py','search.py','selected_search.py','env.py','safety.py','geometry.py','gazebo_env.py','gazebo.py','generalization_gazebo.py']]}
    atomic_json(bundle/'candidate.json',dict(selected=best,model_sha256=model_sha,protocol=protocol,source_sha256=source_sha,status='frozen_before_holdout'))
    for name in source_sha:
        target=bundle/'source_snapshot'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(name,target)
    stage('static_regression')
    run(['scripts/regress_dynamic.py','--profile','gap','--seed','3000004000','--selection',str(ROOT/'selection.json'),'--out',str(ROOT/'static_regression.json')],ROOT/'static_regression.log')
    regression=json.loads((ROOT/'static_regression.json').read_text())['rows']
    static_families={x['family'] for x in regression}
    static_ok=(len(regression)==100 and sum(x['success'] for x in regression)>=95 and not any(x['collision'] for x in regression) and all(sum(x['success'] for x in regression if x['family']==f)>=18 for f in static_families))
    if not static_ok:stage('static_regression_gate_failed');return
    stage('final_cpu_holdout',selected=best,model_sha256=model_sha)
    def cpu(f):run(['scripts/eval_dynamic.py','--profile','gap','--model',str(bundle/'model.zip'),'--families',f,'--count','250','--seed','7000000000','--out',str(ROOT/f'final_cpu_{f}.json')],ROOT/f'final_cpu_{f}.log')
    with concurrent.futures.ThreadPoolExecutor(3) as pool:list(pool.map(cpu,FAMILIES))
    cpu_rows=sum([json.loads((ROOT/f'final_cpu_{f}.json').read_text())['rows'] for f in FAMILIES],[])
    cpu_gate=min(x['min_dynamic_clearance'] for x in cpu_rows)>=.10 and len(cpu_rows)==1000 and sum(x['success'] for x in cpu_rows)>=950 and not any(x['collision'] for x in cpu_rows) and all(sum(x['success'] for x in cpu_rows if x['family']==f)>=225 for f in FAMILIES)
    atomic_json(ROOT/'final_cpu.json',dict(passed=cpu_gate,rows=cpu_rows))
    if not cpu_gate:stage('cpu_gate_failed');return
    stage('final_native_holdout')
    def native(f):run(['scripts/physical_dynamic.py','--profile','gap','--model',str(bundle/'model.zip'),'--families',f,'--count','25','--seed','7100000000','--root',str(ROOT/f'final_native_{f}'),'--resume'],ROOT/f'final_native_{f}.log',f'echorescue_v6_gap_final_{f}')
    with concurrent.futures.ThreadPoolExecutor(4) as pool:list(pool.map(native,FAMILIES))
    native_rows=sum([json.loads((ROOT/f'final_native_{f}/results.json').read_text()) for f in FAMILIES],[])
    def hold_ok(x):
        h=x['hover'];return not x['success'] or (h and not h['collision'] and h['displacement_m']<=.3 and h['speed_m_s']<=.2)
    motion_ok=all(x['max_motion_error']<=.15 and all(d>=.5 for d in x['mover_displacements']) for x in native_rows)
    native_gate=min(x['min_dynamic_clearance'] for x in native_rows)>=.10 and motion_ok and len(native_rows)==100 and sum(x['success'] for x in native_rows)>=95 and not any(x['collision'] for x in native_rows) and all(hold_ok(x) for x in native_rows)
    atomic_json(ROOT/'final_native.json',dict(passed=native_gate,rows=native_rows))
    card=json.loads((bundle/'candidate.json').read_text());card['status']='passed_cpu_and_native_dynamic_gates' if native_gate else 'native_gate_failed';atomic_json(bundle/'candidate.json',card)
    stage('qualified' if native_gate else 'native_gate_failed',model_sha256=model_sha,cpu_goals=sum(x['success'] for x in cpu_rows),native_goals=sum(x['success'] for x in native_rows))

if __name__=='__main__':
    import fcntl
    ROOT.mkdir(parents=True,exist_ok=True)
    _lock=(ROOT/'campaign.lock').open('w')
    fcntl.flock(_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    _lock.write(str(os.getpid()));_lock.flush()
    try:main()
    except Exception as e:stage('error',error=repr(e));raise
