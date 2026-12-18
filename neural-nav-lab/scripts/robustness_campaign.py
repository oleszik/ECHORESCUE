"""Local, resumable v5 robustness qualification. Never selects against final holdout results."""
import os,time,json,subprocess,hashlib,shutil,concurrent.futures
from pathlib import Path
from echorescue_nav.generalization import FAMILIES
from echorescue_nav.training import atomic_json
ROOT=Path('runs/robustness_v5');PY=str(Path('.venv/bin/python').absolute())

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
    stage('waiting_for_training')
    while not all((ROOT/f'seed{s}/training.json').exists() for s in range(3)):time.sleep(5)
    probe=json.loads((ROOT/'frame_probe/results.json').read_text());assert len(probe)==4 and all(x['passed'] for x in probe),'Native coordinate probe not passed'
    pilot=json.loads((ROOT/'native_baseline_dev/results.json').read_text());assert len(pilot)==5 and all(x['success'] and not x['collision'] for x in pilot),'Native development pilot not passed'
    stage('development_selection')
    def dev(s):
        model=ROOT/f'seed{s}/checkpoint_000000262144.zip'
        run(['scripts/eval_robustness.py','--model',str(model),'--count','20','--out',str(ROOT/f'dev_seed{s}.json')],ROOT/f'dev_seed{s}.log')
        data=json.loads((ROOT/f'dev_seed{s}.json').read_text());rows=data['rows']
        return dict(seed=s,model=str(model),goals=sum(x['success'] for x in rows),collisions=sum(x['collision'] for x in rows),mean_steps=sum(x['steps'] for x in rows)/len(rows),episodes=len(rows))
    with concurrent.futures.ThreadPoolExecutor(3) as pool:scores=list(pool.map(dev,range(3)))
    scores.sort(key=lambda x:(-x['goals'],x['collisions'],x['mean_steps'],x['seed']));best=scores[0]
    atomic_json(ROOT/'selection.json',dict(scores=scores,selected=best))
    if best['goals']<95 or best['collisions']:stage('development_gate_failed',scores=scores);return
    from echorescue_nav.robust_artifacts import verify_candidate
    if Path('models/planner_ppo_v5/candidate.json').exists():verify_candidate('models/planner_ppo_v5/model.zip')
    bundle=Path('models/planner_ppo_v5');bundle.mkdir(parents=True,exist_ok=True);shutil.copy2(best['model'],bundle/'model.zip')
    model_sha=hashlib.sha256((bundle/'model.zip').read_bytes()).hexdigest()
    protocol=json.loads((ROOT/'protocol.json').read_text());source_sha={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path('echorescue_nav')/name for name in ['robust_sensing.py','robust_env.py','robust_native.py','generalization.py','detour_scenes.py','mapping.py','search.py','selected_search.py','env.py','safety.py','geometry.py','gazebo_env.py','gazebo.py','generalization_gazebo.py']]}
    atomic_json(bundle/'candidate.json',dict(selected=best,model_sha256=model_sha,protocol=protocol,source_sha256=source_sha,status='frozen_before_holdout'))
    stage('final_cpu_holdout',selected=best,model_sha256=model_sha)
    def cpu(f):run(['scripts/eval_robustness.py','--model',str(bundle/'model.zip'),'--families',f,'--count','200','--seed','4000000000','--out',str(ROOT/f'final_cpu_{f}.json')],ROOT/f'final_cpu_{f}.log')
    with concurrent.futures.ThreadPoolExecutor(3) as pool:list(pool.map(cpu,FAMILIES))
    cpu_rows=sum([json.loads((ROOT/f'final_cpu_{f}.json').read_text())['rows'] for f in FAMILIES],[])
    cpu_gate=len(cpu_rows)==1000 and sum(x['success'] for x in cpu_rows)>=950 and not any(x['collision'] for x in cpu_rows) and all(sum(x['success'] for x in cpu_rows if x['family']==f)>=180 for f in FAMILIES)
    atomic_json(ROOT/'final_cpu.json',dict(passed=cpu_gate,rows=cpu_rows))
    if not cpu_gate:stage('cpu_gate_failed');return
    stage('final_native_holdout')
    def native(f):run(['scripts/physical_robustness.py','--model',str(bundle/'model.zip'),'--families',f,'--count','20','--seed','4100000000','--root',str(ROOT/f'final_native_{f}'),'--resume'],ROOT/f'final_native_{f}.log',f'echorescue_v5_final_{f}')
    with concurrent.futures.ThreadPoolExecutor(5) as pool:list(pool.map(native,FAMILIES))
    native_rows=sum([json.loads((ROOT/f'final_native_{f}/results.json').read_text()) for f in FAMILIES],[])
    def hold_ok(x):
        h=x['hover'];return not x['success'] or (h and not h['collision'] and h['displacement_m']<=.3 and h['speed_m_s']<=.2)
    native_gate=len(native_rows)==100 and sum(x['success'] for x in native_rows)>=95 and not any(x['collision'] for x in native_rows) and all(hold_ok(x) for x in native_rows)
    atomic_json(ROOT/'final_native.json',dict(passed=native_gate,rows=native_rows))
    card=json.loads((bundle/'candidate.json').read_text());card['status']='passed_cpu_and_native_generalization_gates' if native_gate else 'native_gate_failed';atomic_json(bundle/'candidate.json',card)
    stage('qualified' if native_gate else 'native_gate_failed',model_sha256=model_sha,cpu_goals=sum(x['success'] for x in cpu_rows),native_goals=sum(x['success'] for x in native_rows))

if __name__=='__main__':
    import fcntl
    ROOT.mkdir(parents=True,exist_ok=True)
    _lock=(ROOT/'campaign.lock').open('w')
    fcntl.flock(_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    _lock.write(str(os.getpid()));_lock.flush()
    try:main()
    except Exception as e:stage('error',error=repr(e));raise
