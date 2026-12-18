"""Frozen fresh-seed moving-room cohort. Failures are retained, never retried."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
from echorescue_nav.training import atomic_json
from echorescue_nav.mission_audit import verify_frozen
from echorescue_nav.room_coherent_evaluation import assess
ROOT=Path('experiments/room_coherent_holdout_1')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def protocol():
 p=ROOT/'protocol.json'
 if p.exists():return json.loads(p.read_text())
 previous=json.loads(Path('experiments/room_surface_holdout_1/protocol.json').read_text());sources=dict(previous['source_sha256'])
 for name in ['echorescue_nav/room_refuge_hybrid.py','echorescue_nav/room_traffic_world.py','echorescue_nav/room_refuge_safety.py','echorescue_nav/room_refuge_hybrid_evaluation.py','scripts/room_refuge_hybrid_mission.py','scripts/room_refuge_hybrid_holdout.py','tests/test_room_refuge_safety.py','tests/test_room_refuge_hybrid_evaluation.py']:sources[name]=sha(name)
 for name in ['echorescue_nav/room_refuge_navigation.py','echorescue_nav/room_refuge_control.py','tests/test_room_refuge.py','echorescue_nav/room_volume_safety.py']:sources[name]=sha(name)
 for name in ['echorescue_nav/room_refuge_hybrid_navigation.py','echorescue_nav/room_refuge_hybrid_control.py','tests/test_room_refuge_hybrid.py']:sources[name]=sha(name)
 for name in ['echorescue_nav/room_uncertain.py','echorescue_nav/room_uncertain_safety.py','echorescue_nav/room_uncertain_tracking.py','echorescue_nav/room_uncertain_navigation.py','echorescue_nav/room_uncertain_world.py','echorescue_nav/room_uncertain_evaluation.py','scripts/room_uncertain_mission.py','scripts/room_uncertain_holdout.py','tests/test_room_uncertain_safety.py','tests/test_room_uncertain_regression.py','tests/test_room_uncertain_tracking.py','tests/test_room_uncertain_evaluation.py']:sources[name]=sha(name)
 for name in ['echorescue_nav/room_surface.py','echorescue_nav/room_surface_safety.py','echorescue_nav/room_surface_tracking.py','echorescue_nav/room_surface_navigation.py','echorescue_nav/room_surface_evaluation.py','scripts/room_surface_mission.py','scripts/room_surface_holdout.py','tests/test_room_surface_tracking.py','tests/test_room_surface_regression.py','tests/test_room_surface_integration.py','tests/test_room_surface_evaluation.py','scripts/room_surface_perception_holdout.py','scripts/room_surface_encounter.py']:sources[name]=sha(name)
 for name in ['echorescue_nav/room_motion_forecast.py','echorescue_nav/room_coherent.py','echorescue_nav/room_coherent_safety.py','echorescue_nav/room_coherent_navigation.py','echorescue_nav/room_coherent_evaluation.py','scripts/room_coherent_mission.py','scripts/room_coherent_holdout.py','scripts/room_coherent_encounter.py','scripts/room_coherent_perception_replay.py','tests/test_room_coherent_forecast.py','tests/test_room_coherent_regression.py','tests/test_room_coherent_evaluation.py']:sources[name]=sha(name)
 jobs=[dict(name=f'cpu-{i}',backend='cpu',seed=37010000000+2*i,count=2) for i in range(4)]+[dict(name=f'native-{i}',backend='native',seed=37010001000+i,count=1) for i in range(2)]
 data=dict(source_sha256=sources,model_sha256=previous['model_sha256'],jobs=jobs,expected=20,created_at=time.time(),scope='One-frame detection-loss planning reserve; motion-only anticipatory-retreat trigger (static clearance unchanged); separate genuine traffic waiting versus static routing failure. Independent planning/safety instances share measured risk forecast equations; conservative XY motion-region A* overlay, observed reachable staging, existing <=0.4m arrival-region planning, previewed command and strict risk/bound agreement gates. Measured prior-free-space surface innovation over 0.7-1.8 seconds validates compact-body motion; >=4 vertically supported returns and >=2 neighboring prior rays; no scene truth/IDs in guard; unchanged 0.8m/s unknown envelope and all old clearance gates. 128x13 LiDAR (CPU adds two vertical rays); 0.35m sensor clustering; measured approaching/unconfirmed hazards bounded at 0.8m/s; retained risk memory; sensor-derived static surfaces excluded only from extra unknown growth; no PPO retraining. Waypoint tracking with norm<=0.025 frozen-PPO command residual, timed/refuge/flow coordination and local target adapter; observed portal staging and coverage-qualified safe inspection vantages; unchanged physical, beacon, coverage, return, timing and 0.65m bound gates; no default promotion',gates='All 20 pass; no collisions, >=.20 m actual body and moving-body clearance, <=10pp coverage overstatement; three ordered rooms >=85% measured/80% reference; one reset; correct beacon result; stable home return; every command including hover certified >=.65 m predicted clearance; explicitly unknown zero-command freshness/reacquisition holds allowed, finite violated predictions never allowed; >=10 close-encounter steps; >=.5m actual occupant displacement; native trajectory error <=.15m. No seed replacement, tuning or retries of recorded failures.')
 from echorescue_nav.room_traffic_world import layout
 ROOT.mkdir(parents=True,exist_ok=True);atomic_json(ROOT/'scene-validation.json',{str(seed):layout(seed) for j in jobs for seed in range(j['seed'],j['seed']+j['count'])});atomic_json(p,data)
 snapshot=ROOT/'source_snapshot'
 for name in sources:
  dest=snapshot/name;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(Path(name).read_bytes())
 return data

def verify(p):
 assert verify_frozen()['model_sha256']==p['model_sha256']
 for n,h in p['source_sha256'].items():assert sha(n)==h,'Changed frozen source: '+n

def report(p):
 verify(p);cases=[];missing=[];errors=[]
 for j in p['jobs']:
  folder=ROOT/j['name'];f=folder/'mission-results.json';rows=json.loads(f.read_text()) if f.exists() else [];expected={(s,b) for s in range(j['seed'],j['seed']+j['count']) for b in [True,False]};seen=set()
  if rows:
   ident=json.loads((folder/'mission-identity.json').read_text())
   assert all(ident[k]==j[k] for k in ['backend','seed','count']) and ident['beacon']=='both' and ident['profile']=='v8' and ident['mission_kind']=='room-traffic-coherent-v8' and ident['family']=='traffic' and ident['model_sha256']==p['model_sha256']
   for field,name in [('executive_sha256','echorescue_nav/room_coherent.py'),('safety_sha256','echorescue_nav/room_coherent_safety.py'),('test_adapter_sha256','echorescue_nav/room_uncertain_world.py'),('runner_sha256','scripts/room_coherent_mission.py'),('navigation_sha256','echorescue_nav/room_coherent_navigation.py'),('forecast_sha256','echorescue_nav/room_motion_forecast.py'),('tracking_sha256','echorescue_nav/room_surface_tracking.py'),('geometry_provider_sha256','echorescue_nav/room_traffic_world.py'),('hybrid_navigation_sha256','echorescue_nav/room_refuge_hybrid_navigation.py'),('base_navigation_sha256','echorescue_nav/room_refuge_navigation.py'),('control_adapter_sha256','echorescue_nav/room_refuge_hybrid_control.py')]:assert ident[field]==p['source_sha256'][name]
  for r in rows:
   key=(r['seed'],r['beacon_present'])
   if key in seen or key not in expected:errors.append(dict(job=j['name'],key=key))
   seen.add(key);checked=assess(r)
   case={k:r[k] for k in ['seed','beacon_present','collision','steps','phase','aborted','returned','home_error_m','min_body_clearance_m','min_dynamic_clearance_m','max_coverage_overstatement','encounter_steps','max_mover_displacement_m','max_actor_path_error_m','motion_vetoes','anticipatory_retreats','best_effort_escapes','unsafe_holds','refuge_selections','traffic_resumes','traffic_wait_steps','traffic_follow_steps','moving_refuges','sensor_rays','unclassified_escapes','cloud_approach_events']};case.update(job=j['name'],backend=j['backend'],rooms=len(r['room_results']),**checked);cases.append(case)
  missing.extend(dict(job=j['name'],seed=s,beacon_present=b) for s,b in sorted(expected-seen))
 complete=not missing and not errors and len(cases)==p['expected'];v=dict(complete=complete,passed=complete and all(c['passed'] for c in cases),expected=p['expected'],recorded=len(cases),successful=sum(c['passed'] for c in cases),collisions=sum(c['collision'] for c in cases),cases=cases,missing=missing,errors=errors,protocol_sha256=sha(ROOT/'protocol.json'));atomic_json(ROOT/'verdict.json',v);return v

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--run',action='store_true');a=ap.parse_args();p=protocol();verify(p)
 if a.run:
  workers=[]
  for j in p['jobs']:
   folder=ROOT/j['name'];folder.mkdir(exist_ok=True);cmd=[sys.executable,'scripts/room_coherent_mission.py','--backend',j['backend'],'--seed',str(j['seed']),'--count',str(j['count']),'--beacon','both','--output',str(folder)]
   if (folder/'mission-identity.json').exists():cmd.append('--resume')
   env=dict(os.environ,PYTHONPATH=str(Path.cwd()),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',GZ_PARTITION='echorescue_room_coherent_'+j['name'])
   if j['backend']=='native':cmd=['bash','-c','source /opt/ros/lyrical/setup.bash; export PYTHONPATH="$1:$PYTHONPATH"; shift; exec "$@"','room-traffic',str(Path.cwd())]+cmd
   log=(folder/'worker.log').open('ab');child=subprocess.Popen(cmd,env=env,stdout=log,stderr=subprocess.STDOUT);workers.append((j,child,log));atomic_json(folder/'launch.json',dict(command=cmd,pid=child.pid,started_at=time.time(),partition=env['GZ_PARTITION']))
  old=None
  while workers:
   for j,child,log in workers[:]:
    if child.poll() is not None:atomic_json(ROOT/j['name']/'exit.json',dict(code=child.returncode,finished_at=time.time()));log.close();workers.remove((j,child,log))
   v=report(p);status={k:v[k] for k in ['recorded','successful','collisions','complete']}
   if status!=old:print(json.dumps(status),flush=True);old=status
   if workers:time.sleep(5)
 v=report(p);print(json.dumps({k:v[k] for k in ['complete','passed','expected','recorded','successful','collisions']}),flush=True);return 0 if v['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
