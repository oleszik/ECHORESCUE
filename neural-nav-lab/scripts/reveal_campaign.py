"""Predeclared local V8 selection, regression, frozen CPU and native gates."""
import os,time,json,hashlib,shutil,subprocess,concurrent.futures,fcntl
from pathlib import Path
from echorescue_nav.training import atomic_json
from echorescue_nav.reveal_scenes import FAMILIES
from echorescue_nav.robust_artifacts import verify_candidate
R=Path('runs/reveal_v8');PY=str(Path('.venv/bin/python').absolute());B=Path('models/planner_ppo_v8')
def stage(name,**data):atomic_json(R/'campaign_status.json',dict(stage=name,time=time.time(),**data));print(name,data,flush=True)
def run(args,log,partition=None):
 e=os.environ.copy();e['PYTHONPATH']=str(Path.cwd())+':'+e.get('PYTHONPATH','');e['OMP_NUM_THREADS']='1';e['LP_NUM_THREADS']='2'
 if partition:e['GZ_PARTITION']=partition
 with Path(log).open('a') as h:subprocess.run([PY,*args],env=e,stdout=h,stderr=subprocess.STDOUT,check=True)
def rows(path):return json.loads(Path(path).read_text())['rows']
def scenario_ok(x):
 if x['family']=='varied_reveal':return x['initial_actor_visibility']<=.25 and x['maximum_actor_visibility']>=.5 and x['first_reveal_distance_m'] is not None
 return (x['initial_actor_visibility']>=.5 and x['maximum_actor_visibility']>=.5 and x['completed_reocclusions']>=1 and x['tracked_reocclusions']>=1 and x['track_reacquisitions']>=1 and x['max_track_reacquisition_delay_s']<=2. and x['max_completed_reocclusion_s']>=(2. if x['family']=='reoccluded_short' else 6.) and x['max_survey_hold_error_m']<=.3)
def finish(status):
 c=json.loads((B/'candidate.json').read_text());c['status']=status;atomic_json(B/'candidate.json',c);stage(status)
def main():
 verify_candidate('models/planner_ppo_v7/model.zip');stage('training')
 while not all((R/f'seed{s}/training.json').exists() for s in range(3)):time.sleep(5)
 while not (R/'native_reacquisition_pilot/results.json').exists() or len(json.loads((R/'native_reacquisition_pilot/results.json').read_text()))<3:time.sleep(5)
 pilot=json.loads((R/'native_reacquisition_pilot/results.json').read_text());assert all(x['success'] and not x['collision'] and scenario_ok(x) for x in pilot),'Native development evidence failed'
 stage('development_selection')
 candidates=[('base','models/planner_ppo_v7/model.zip')]+[(str(s),str(R/f'seed{s}/checkpoint_000000360448.zip')) for s in range(3)]
 def dev(item):
  name,model=item;out=R/f'dev_{name}.json';run(['scripts/eval_reveal.py','--model',model,'--count','30','--seed','12030000000','--out',str(out)],R/f'dev_{name}.log');a=rows(out)
  return dict(name=name,model=model,goals=sum(x['success'] for x in a),collisions=sum(x['collision'] for x in a),mean_steps=sum(x['steps'] for x in a)/len(a),episodes=len(a))
 with concurrent.futures.ThreadPoolExecutor(3) as p:scores=list(p.map(dev,candidates))
 scores.sort(key=lambda x:(-x['goals'],x['collisions'],x['mean_steps'],x['name']));best=scores[0];atomic_json(R/'selection.json',dict(selected=best,scores=scores))
 if best['goals']<86 or best['collisions']:stage('development_gate_failed',scores=scores);return
 B.mkdir(exist_ok=True,parents=True)
 if (B/'candidate.json').exists():verify_candidate(B/'model.zip')
 shutil.copy2(best['model'],B/'model.zip');old=json.loads(Path('models/planner_ppo_v7/candidate.json').read_text())['source_sha256'];names=list(old)+['echorescue_nav/reveal_scenes.py','echorescue_nav/reveal_env.py','echorescue_nav/reveal_native.py','echorescue_nav/reveal_evidence.py'];sources={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in names}
 atomic_json(B/'candidate.json',dict(status='frozen_before_holdout',selected=best,model_sha256=hashlib.sha256((B/'model.zip').read_bytes()).hexdigest(),source_sha256=sources,protocol=json.loads((R/'protocol.json').read_text())))
 for name in sources:
  dst=B/'source_snapshot'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(name,dst)
 stage('regression')
 run(['scripts/eval_stress.py','--model',str(B/'model.zip'),'--count','30','--seed','13300000000','--out',str(R/'v7_regression.json')],R/'v7_regression.log')
 run(['scripts/regress_dynamic.py','--profile','measured','--seed','3000008000','--selection',str(R/'selection.json'),'--out',str(R/'static_regression.json')],R/'static_regression.log')
 run(['scripts/eval_dynamic.py','--profile','measured','--model',str(B/'model.zip'),'--count','25','--seed','13200000000','--out',str(R/'v6_regression.json')],R/'v6_regression.log')
 for path,total,minimum,family_min in [(R/'v7_regression.json',90,86,27),(R/'static_regression.json',100,95,18),(R/'v6_regression.json',100,95,23)]:
  a=rows(path)
  if len(a)!=total or sum(x['success'] for x in a)<minimum or any(x['collision'] for x in a) or any(sum(x['success'] for x in a if x['family']==f)<family_min for f in {x['family'] for x in a}):finish('regression_gate_failed');return
 stage('final_cpu_holdout')
 def cpu(f):run(['scripts/eval_reveal.py','--model',str(B/'model.zip'),'--count','300','--seed','13000000000','--families',f,'--out',str(R/f'final_cpu_{f}.json')],R/f'final_cpu_{f}.log')
 with concurrent.futures.ThreadPoolExecutor(3) as p:list(p.map(cpu,FAMILIES))
 a=sum([rows(R/f'final_cpu_{f}.json') for f in FAMILIES],[])
 passed=len(a)==900 and sum(x['success'] for x in a)>=855 and not any(x['collision'] for x in a) and min(x['min_dynamic_clearance'] for x in a)>=.10 and all(sum(x['success'] for x in a if x['family']==f)>=270 for f in FAMILIES) and all(scenario_ok(x) for x in a)
 atomic_json(R/'final_cpu.json',dict(passed=passed,rows=a))
 if not passed:finish('cpu_gate_failed');return
 stage('final_native_holdout')
 def native(f):run(['scripts/physical_reveal.py','--model',str(B/'model.zip'),'--count','30','--seed','13100000000','--families',f,'--root',str(R/f'final_native_{f}'),'--resume'],R/f'final_native_{f}.log',f'echorescue_v8_final_{f}')
 with concurrent.futures.ThreadPoolExecutor(3) as p:list(p.map(native,FAMILIES))
 a=sum([json.loads((R/f'final_native_{f}/results.json').read_text()) for f in FAMILIES],[])
 passed=len(a)==90 and sum(x['success'] for x in a)>=86 and not any(x['collision'] for x in a) and min(x['min_dynamic_clearance'] for x in a)>=.10 and all(sum(x['success'] for x in a if x['family']==f)>=27 for f in FAMILIES) and all(scenario_ok(x) and x['max_motion_error']<=.15 and min(x['mover_displacements'])>=.5 and (not x['success'] or (not x['hover']['collision'] and x['hover']['displacement_m']<=.3 and x['hover']['speed_m_s']<=.2)) for x in a)
 atomic_json(R/'final_native.json',dict(passed=passed,rows=a));finish('passed_cpu_and_native_reveal_gates' if passed else 'native_gate_failed')
if __name__=='__main__':
 R.mkdir(exist_ok=True,parents=True);lock=(R/'campaign.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 try:main()
 except Exception as e:stage('error',error=str(e));raise
