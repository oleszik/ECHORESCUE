"""Fixed unseen-layout/clutter test of the frozen room executive; no tuning."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
from echorescue_nav.training import atomic_json
from echorescue_nav.mission_audit import verify_frozen,audit
ROOT=Path('experiments/room_clutter_holdout_1')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def get_protocol():
 file=ROOT/'protocol.json'
 if file.exists():return json.loads(file.read_text())
 old=json.loads(Path('experiments/room_exploration_3/protocol.json').read_text());jobs=[]
 for shard in range(4):jobs.append(dict(name=f'cpu-{shard}',backend='cpu',seed=29010000000+2*shard,count=2))
 for shard in range(2):jobs.append(dict(name=f'native-{shard}',backend='native',seed=29010001000+shard,count=1))
 p=dict(scope='Frozen floor-plan-assisted room executive on wider middle rooms, mirrored offset doors and five unseen furniture obstacles',candidate_sha256=old['source_sha256'],model_sha256=old['model_sha256'],test_sha256={n:sha(n) for n in ['echorescue_nav/room_clutter_world.py','scripts/room_clutter_mission.py','scripts/room_clutter_holdout.py','tests/test_room_clutter.py']},jobs=jobs,expected=20,created_at=time.time(),gate='All 20 episodes complete and pass; zero collisions; valid command audits; one reset; three entered/completed rooms; unchanged coverage thresholds. No seed replacement or retry of recorded failures.',coverage=old['coverage'])
 ROOT.mkdir(parents=True,exist_ok=True)
 from echorescue_nav.room_clutter_world import layout
 atomic_json(ROOT/'scene-validation.json',{str(seed):layout(seed) for job in jobs for seed in range(job['seed'],job['seed']+job['count'])})
 atomic_json(file,p);return p

def verify(p):
 assert verify_frozen()['model_sha256']==p['model_sha256']
 for files in [p['candidate_sha256'],p['test_sha256']]:
  for n,h in files.items():assert sha(n)==h,'Changed source: '+n

def report(p):
 verify(p);cases=[];missing=[];errors=[]
 for job in p['jobs']:
  folder=ROOT/job['name'];file=folder/'mission-results.json';rows=json.loads(file.read_text()) if file.exists() else []
  expected={(s,b) for s in range(job['seed'],job['seed']+job['count']) for b in [True,False]};seen=set()
  if rows:
   ident=json.loads((folder/'mission-identity.json').read_text())
   assert all(ident[k]==job[k] for k in ['backend','seed','count']) and ident['beacon']=='both'
   for field,names,key in [('model_sha256',None,None),('executive_sha256',p['candidate_sha256'],'echorescue_nav/room_exploration.py'),('room_world_sha256',p['candidate_sha256'],'echorescue_nav/room_world.py'),('test_adapter_sha256',p['test_sha256'],'echorescue_nav/room_clutter_world.py'),('runner_sha256',p['test_sha256'],'scripts/room_clutter_mission.py')]:assert ident[field]==(p['model_sha256'] if names is None else names[key])
  for row in rows:
   key=(row['seed'],row['beacon_present'])
   if key in seen or key not in expected:errors.append(dict(job=job['name'],key=key))
   seen.add(key);checked=audit(row['control_trace']);completed=row['room_results'];reference=row['reference_coverage'];measured=row['coverage']
   coverage=len(completed)==3 and [r['room'] for r in completed]==[0,1,2] and all(r['coverage']>=.85 and r['completed_step']<=row['return_started_step'] for r in completed) and reference['rooms_entered']==[0,1,2] and min(reference['coverage_by_room'])>=.8
   passed=bool(row['passed'] and checked['passed'] and not row['collision'] and row['reset_count']==1 and coverage)
   cases.append(dict(job=job['name'],backend=job['backend'],seed=key[0],beacon_present=key[1],variant=row['evaluation_scene']['variant'],passed=passed,collision=row['collision'],aborted=row['aborted'],phase=row['phase'],rooms=len(completed),returned=row['returned'],settled=row['settled'],beacon_found=row['beacon_found'],correct_search=row['correct_search_result'],measured_coverage=measured['coverage_by_room'],reference_coverage=reference['coverage_by_room'],coverage_passed=coverage,audit_passed=checked['passed'],steps=row['steps'],home_error_m=row['home_error_m']))
  missing.extend(dict(job=job['name'],seed=s,beacon_present=b) for s,b in sorted(expected-seen))
 complete=not missing and not errors and len(cases)==p['expected']
 verdict=dict(complete=complete,passed=complete and all(r['passed'] for r in cases),recorded=len(cases),expected=p['expected'],successful=sum(r['passed'] for r in cases),collisions=sum(r['collision'] for r in cases),cases=cases,missing=missing,errors=errors,protocol_sha256=sha(ROOT/'protocol.json'))
 atomic_json(ROOT/'verdict.json',verdict);return verdict

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--run',action='store_true');a=ap.parse_args();p=get_protocol();verify(p)
 if a.run:
  workers=[]
  for job in p['jobs']:
   folder=ROOT/job['name'];folder.mkdir(exist_ok=True)
   command=[sys.executable,'scripts/room_clutter_mission.py','--backend',job['backend'],'--seed',str(job['seed']),'--count',str(job['count']),'--beacon','both','--output',str(folder)]
   if (folder/'mission-identity.json').exists():command.append('--resume')
   env=dict(os.environ,PYTHONPATH=str(Path.cwd()),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',GZ_PARTITION='echorescue_room_clutter_'+job['name'])
   if job['backend']=='native':command=['bash','-c','source /opt/ros/lyrical/setup.bash; export PYTHONPATH="$1:$PYTHONPATH"; shift; exec "$@"','room-clutter',str(Path.cwd())]+command
   log=(folder/'worker.log').open('ab');child=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT);workers.append((job,child,log));atomic_json(folder/'launch.json',dict(command=command,pid=child.pid,started_at=time.time(),partition=env['GZ_PARTITION']))
  previous=None
  while workers:
   for job,child,log in workers[:]:
    if child.poll() is not None:atomic_json(ROOT/job['name']/'exit.json',dict(code=child.returncode,finished_at=time.time()));log.close();workers.remove((job,child,log))
   result=report(p);status={k:result[k] for k in ['recorded','successful','collisions','complete']}
   if status!=previous:print(json.dumps(status),flush=True);previous=status
   if workers:time.sleep(5)
 result=report(p);print(json.dumps({k:result[k] for k in ['complete','passed','expected','recorded','successful','collisions']}),flush=True);return 0 if result['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
