"""Frozen, resumable held-out validation; never tunes or retries failed episodes."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
from echorescue_nav.training import atomic_json
from echorescue_nav.mission_audit import verify_frozen,audit
ROOT=Path('experiments/multi_area_holdout_1')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def protocol():
 p=ROOT/'protocol.json'
 if p.exists():return json.loads(p.read_text())
 frozen=json.loads(Path('experiments/multi_area_1/protocol.json').read_text())
 jobs=[]
 for profile,family in [('v6','doorway'),('near','crossing_loss')]:
  for shard in range(2):jobs.append(dict(name=f'cpu-{family}-{shard}',profile=profile,family=family,backend='cpu',seed=27011000000+shard*4,count=4))
  jobs.append(dict(name=f'native-{family}',profile=profile,family=family,backend='native',seed=27011001000,count=2))
 x=dict(schema=1,created_at=time.time(),scope=frozen['scope'],source_sha256=frozen['source_sha256'],model_sha256=frozen['frozen_navigation']['model_sha256'],jobs=jobs,expected_cpu=32,expected_native=8,promotion_gates=dict(all_expected_unique_episodes=True,completion_rate=1.,collisions=0,all_command_audits=True,single_reset=True,three_searches_before_return=True),policy='No tuning, seed replacement, or retry of recorded failures; incomplete cohorts cannot pass. Original single-area default remains unless all gates pass.')
 ROOT.mkdir(parents=True,exist_ok=True);atomic_json(p,x);return x

def verify(p):
 f=verify_frozen();assert f['model_sha256']==p['model_sha256']
 for n,h in p['source_sha256'].items():assert sha(n)==h,'Frozen candidate changed: '+n
 old=json.loads(Path('experiments/search_return_2/protocol.json').read_text())
 for n,h in old['source_sha256'].items():assert sha(n)==h,'Frozen dependency changed: '+n

def report(p):
 verify(p);cases=[];missing=[];errors=[]
 for job in p['jobs']:
  folder=ROOT/job['name'];file=folder/'mission-results.json'
  rows=json.loads(file.read_text()) if file.exists() else []
  expected={(seed,present) for seed in range(job['seed'],job['seed']+job['count']) for present in [True,False]};seen=set()
  if rows:
   ident=json.loads((folder/'mission-identity.json').read_text())
   for key in ['profile','family','backend','seed','count']:assert ident[key]==job[key],f'Identity mismatch {job["name"]} {key}'
   assert ident['beacon']=='both' and ident['model_sha256']==p['model_sha256'] and ident['executive_sha256']==p['source_sha256']['echorescue_nav/multi_area.py'] and ident['runner_sha256']==p['source_sha256']['scripts/multi_area_mission.py']
  for row in rows:
   key=(row['seed'],row['beacon_present'])
   if key not in expected or key in seen:errors.append(dict(job=job['name'],error='Unexpected or duplicate episode',key=key))
   seen.add(key);contract=audit(row['control_trace']);areas=row['area_results']
   ordered=len(areas)==3 and [a['area_index'] for a in areas]==[0,1,2] and all(a['completed_step']<=row['return_started_step'] for a in areas)
   safe=not row['collision'] and contract['passed'] and row['reset_count']==1
   passed=bool(row['passed'] and safe and ordered and row['returned'] and row['settled'] and row['correct_search_result'])
   cases.append(dict(job=job['name'],seed=key[0],beacon_present=key[1],backend=job['backend'],family=job['family'],passed=passed,reported_pass=row['passed'],collision=row['collision'],audit_passed=contract['passed'],areas_completed=len(areas),ordered=ordered,reset_count=row['reset_count'],aborted=row['aborted'],phase=row['phase'],returned=row['returned'],settled=row['settled'],beacon_found=row['beacon_found'],steps=row['steps'],home_error_m=row['home_error_m'],max_lidar_age_s=max(r['control_sensor_age'] for r in row['control_trace'])))
  missing.extend(dict(job=job['name'],seed=s,beacon_present=b) for s,b in sorted(expected-seen))
 complete=not missing and not errors and len(cases)==40
 out=dict(complete=complete,passed=complete and all(c['passed'] for c in cases),promotion_ready=complete and all(c['passed'] for c in cases),expected=40,recorded=len(cases),successful=sum(c['passed'] for c in cases),collisions=sum(c['collision'] for c in cases),missing=missing,errors=errors,cases=cases,protocol_sha256=sha(ROOT/'protocol.json'),updated_at=time.time())
 atomic_json(ROOT/'verdict.json',out);return out

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--run',action='store_true');ap.add_argument('--report',action='store_true');a=ap.parse_args();p=protocol();verify(p)
 if a.run:
  workers=[]
  for job in p['jobs']:
   folder=ROOT/job['name'];folder.mkdir(exist_ok=True)
   command=[sys.executable,'scripts/multi_area_mission.py','--profile',job['profile'],'--family',job['family'],'--backend',job['backend'],'--seed',str(job['seed']),'--count',str(job['count']),'--beacon','both','--output',str(folder)]
   if (folder/'mission-identity.json').exists():command.append('--resume')
   env=dict(os.environ,PYTHONPATH=str(Path.cwd()),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',GZ_PARTITION='echorescue_holdout_'+job['name'])
   if job['backend']=='native':command=['bash','-c','source /opt/ros/lyrical/setup.bash; export PYTHONPATH="$1:$PYTHONPATH"; shift; exec "$@"','echorescue-holdout',str(Path.cwd())]+command
   log=(folder/'worker.log').open('ab');child=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT);workers.append((job,child,log));atomic_json(folder/'launch.json',dict(command=command,pid=child.pid,started_at=time.time(),partition=env['GZ_PARTITION']))
  last=None
  while workers:
   for job,child,log in workers[:]:
    if child.poll() is not None:atomic_json(ROOT/job['name']/'exit.json',dict(code=child.returncode,finished_at=time.time()));log.close();workers.remove((job,child,log))
   verdict=report(p);status={k:verdict[k] for k in ['recorded','successful','collisions','complete']}
   if status!=last:print(json.dumps(status),flush=True);last=status
   if workers:time.sleep(5)
 out=report(p);print(json.dumps({k:out[k] for k in ['complete','passed','promotion_ready','expected','recorded','successful','collisions']}),flush=True)
 return 0 if out['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
