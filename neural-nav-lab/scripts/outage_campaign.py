"""Predeclared local V10 selection, regression, frozen CPU and native gates."""
import os,time,json,hashlib,shutil,subprocess,concurrent.futures,fcntl
from pathlib import Path
from echorescue_nav.training import atomic_json
from echorescue_nav.outage_scenes import FAMILIES
from echorescue_nav.robust_artifacts import verify_candidate
R=Path('runs/outage_v10');PY=str(Path('.venv/bin/python').absolute());B=Path('models/planner_ppo_v10')
def stage(name,**data):atomic_json(R/'campaign_status.json',dict(stage=name,time=time.time(),**data));print(name,data,flush=True)
def run(args,log,partition=None):
 e=os.environ.copy();e['PYTHONPATH']=str(Path.cwd())+':'+e.get('PYTHONPATH','');e['OMP_NUM_THREADS']='1';e['LP_NUM_THREADS']='2'
 if partition:e['GZ_PARTITION']=partition
 with Path(log).open('a') as h:subprocess.run([PY,*args],env=e,stdout=h,stderr=subprocess.STDOUT,check=True)
def rows(path):return json.loads(Path(path).read_text())['rows']
def scenario_ok(x):
 return (x['dropped_scans']>0 and x['prior_actor_track'] and x['post_outage_actor_track'] and x['post_actor_track_delay_s'] is not None and x['post_actor_track_delay_s']<=2 and x['nonzero_stale_commands']==0 and x['completed_stale_intervals']>=1 and x['max_completed_stale_s']>=(.7 if x['family']=='short_outage' else 2.2) and x['recovery_released'] and x['recovery_release_delay_s']<=2 and x['recovery_trace_audit']['passed'] and (x['family']!='hidden_turn_outage' or (x['hidden_blind_turns']>=1 and x['actor_shift_during_outage_m']>=.2)))
def finish(status):
 c=json.loads((B/'candidate.json').read_text());c['status']=status;atomic_json(B/'candidate.json',c);stage(status)
def main():
 verify_candidate('models/planner_ppo_v9/model.zip');stage('training')
 while not all((R/f'seed{s}/training.json').exists() for s in range(3)):time.sleep(5)
 while not (R/'native_audited_pilot/results.json').exists() or len(json.loads((R/'native_audited_pilot/results.json').read_text()))<3:time.sleep(5)
 pilot=json.loads((R/'native_audited_pilot/results.json').read_text());assert all(x['success'] and not x['collision'] and scenario_ok(x) for x in pilot),'Native development evidence failed'
 stage('development_selection')
 candidates=[('base','models/planner_ppo_v9/model.zip')]+[(str(s),str(R/f'seed{s}/checkpoint_000000376832.zip')) for s in range(3)]
 def dev(item):
  name,model=item;out=R/f'dev_{name}.json';run(['scripts/eval_outage.py','--model',model,'--count','20','--seed','16030000000','--out',str(out)],R/f'dev_{name}.log');a=rows(out)
  return dict(name=name,model=model,goals=sum(x['success'] for x in a),collisions=sum(x['collision'] for x in a),mean_steps=sum(x['steps'] for x in a)/len(a),episodes=len(a),scenario_failures=sum(not scenario_ok(x) for x in a))
 with concurrent.futures.ThreadPoolExecutor(3) as p:scores=list(p.map(dev,candidates))
 scores.sort(key=lambda x:(x['scenario_failures'],-x['goals'],x['collisions'],x['mean_steps'],x['name']));best=scores[0];atomic_json(R/'selection.json',dict(selected=best,scores=scores))
 if best['goals']<57 or best['collisions'] or best['scenario_failures']:stage('development_gate_failed',scores=scores);return
 B.mkdir(exist_ok=True,parents=True)
 if (B/'candidate.json').exists():verify_candidate(B/'model.zip')
 shutil.copy2(best['model'],B/'model.zip');old=json.loads(Path('models/planner_ppo_v9/candidate.json').read_text())['source_sha256'];names=list(old)+['echorescue_nav/outage_scenes.py','echorescue_nav/outage_env.py','echorescue_nav/outage_native.py','echorescue_nav/outage_safety.py','echorescue_nav/outage_audit.py'];sources={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in names}
 atomic_json(B/'candidate.json',dict(status='frozen_before_holdout',selected=best,model_sha256=hashlib.sha256((B/'model.zip').read_bytes()).hexdigest(),source_sha256=sources,protocol=json.loads((R/'protocol.json').read_text())))
 for name in sources:
  dst=B/'source_snapshot'/name;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(name,dst)
 stage('regression')
 for profile,seed in [('static',3000010000),('v6',17200000000),('v7',17300000000),('v8',17400000000),('v9',17500000000)]:
  run(['scripts/regress_outage.py','--profile',profile,'--model',str(B/'model.zip'),'--seed',str(seed),'--out',str(R/f'{profile}_regression.json')],R/f'{profile}_regression.log')
  a=rows(R/f'{profile}_regression.json');expected=100 if profile in ['static','v6'] else 90
  if len(a)!=expected or sum(x['success'] for x in a)<.95*expected or any(x['collision'] for x in a):finish('regression_gate_failed');return
 stage('final_cpu_holdout')
 def cpu(f):run(['scripts/eval_outage.py','--model',str(B/'model.zip'),'--count','200','--seed','17000000000','--families',f,'--out',str(R/f'final_cpu_{f}.json')],R/f'final_cpu_{f}.log')
 with concurrent.futures.ThreadPoolExecutor(3) as p:list(p.map(cpu,FAMILIES))
 a=sum([rows(R/f'final_cpu_{f}.json') for f in FAMILIES],[])
 passed=len(a)==600 and sum(x['success'] for x in a)>=570 and not any(x['collision'] for x in a) and min(x['min_dynamic_clearance'] for x in a)>=.10 and all(sum(x['success'] for x in a if x['family']==f)>=180 for f in FAMILIES) and all(scenario_ok(x) for x in a)
 atomic_json(R/'final_cpu.json',dict(passed=passed,rows=a))
 if not passed:finish('cpu_gate_failed');return
 stage('final_native_holdout')
 def native(f):run(['scripts/physical_outage.py','--model',str(B/'model.zip'),'--count','20','--seed','17100000000','--families',f,'--root',str(R/f'final_native_{f}'),'--resume'],R/f'final_native_{f}.log',f'echorescue_v10_final_{f}')
 with concurrent.futures.ThreadPoolExecutor(3) as p:list(p.map(native,FAMILIES))
 a=sum([json.loads((R/f'final_native_{f}/results.json').read_text()) for f in FAMILIES],[])
 passed=len(a)==60 and sum(x['success'] for x in a)>=57 and not any(x['collision'] for x in a) and min(x['min_dynamic_clearance'] for x in a)>=.10 and all(sum(x['success'] for x in a if x['family']==f)>=18 for f in FAMILIES) and all(scenario_ok(x) and x['max_motion_error']<=.15 and min(x['mover_displacements'])>=.5 and (not x['success'] or (not x['hover']['collision'] and x['hover']['displacement_m']<=.3 and x['hover']['speed_m_s']<=.2)) for x in a)
 atomic_json(R/'final_native.json',dict(passed=passed,rows=a));finish('passed_cpu_and_native_outage_gates' if passed else 'native_gate_failed')
if __name__=='__main__':
 R.mkdir(exist_ok=True,parents=True);lock=(R/'campaign.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 try:main()
 except Exception as e:stage('error',error=str(e));raise
