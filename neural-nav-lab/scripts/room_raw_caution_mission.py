"""Execute/reproduce continuous search-and-return missions with a frozen policy."""
import argparse,json,os,sys,fcntl,time,hashlib,subprocess
from pathlib import Path
from datetime import datetime,timezone
from echorescue_nav.training import atomic_json

def main():
 p=argparse.ArgumentParser();p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--profile',choices=['v33'],default='v33');p.add_argument('--family',choices=['traffic'],default='traffic');p.add_argument('--seed',type=int,default=25000000000);p.add_argument('--count',type=int,default=1);p.add_argument('--beacon',choices=['present','absent','both'],default='present');p.add_argument('--backend',choices=['cpu'],default='cpu');p.add_argument('--output',type=Path,required=True);p.add_argument('--resume',action='store_true');p.add_argument('--stop-on-safety-failure',action='store_true');p.add_argument('--telemetry',type=Path);a=p.parse_args();a.output=a.output.absolute();a.output.mkdir(parents=True,exist_ok=True)
 lock=(a.output/'worker.lock').open('w')
 try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 except BlockingIOError:raise SystemExit('A search-and-return mission is already active')
 telemetry=a.telemetry.absolute() if a.telemetry else a.output;telemetry.mkdir(parents=True,exist_ok=True)
 if telemetry!=a.output:
  telemetry_lock=(telemetry/'worker.lock').open('w')
  try:fcntl.flock(telemetry_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  except BlockingIOError:raise SystemExit('A neural-navigation application run is already active')
 import torch
 from stable_baselines3 import PPO
 from echorescue_nav.qualified_model import selected_card
 from echorescue_nav.mission_audit import verify_frozen
 from echorescue_nav.mission_env import make_env
 from echorescue_nav.room_raw_caution_mission import execute
 import echorescue_nav.room_uncertain_world as room_world
 import echorescue_nav.room_raw_caution_mission as executive
 from echorescue_nav.room_uncertain_world import layout
 room_world.layout=layout;executive.layout=layout
 frozen=verify_frozen();model_dir,card=selected_card();assert card['runtime_kind']=='mission';torch.set_num_threads(1);model=PPO.load(model_dir/'model.zip',device='cpu')
 protocol_sha=None
 protocol=json.loads(Path('experiments/search_return_2/protocol.json').read_text())
 for name,h in protocol['source_sha256'].items():
  if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=h:raise ValueError('Frozen mission dependency changed: '+name)
 identity=dict(raw_caution_sha256=hashlib.sha256(Path('echorescue_nav/room_raw_caution.py').read_bytes()).hexdigest(),raw_caution_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_raw_caution_navigation.py').read_bytes()).hexdigest(),raw_caution_executive_sha256=hashlib.sha256(Path('echorescue_nav/room_raw_caution_executive.py').read_bytes()).hexdigest(),return_region_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_return_region_navigation.py').read_bytes()).hexdigest(),return_region_executive_sha256=hashlib.sha256(Path('echorescue_nav/room_return_region_executive.py').read_bytes()).hexdigest(),return_synthesis_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_return_synthesis_navigation.py').read_bytes()).hexdigest(),return_synthesis_executive_sha256=hashlib.sha256(Path('echorescue_nav/room_return_synthesis_executive.py').read_bytes()).hexdigest(),lateral_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_lateral_navigation.py').read_bytes()).hexdigest(),lateral_executive_sha256=hashlib.sha256(Path('echorescue_nav/room_lateral_executive.py').read_bytes()).hexdigest(),responsive_sensor_sha256=hashlib.sha256(Path('echorescue_nav/room_responsive_probe_sensor.py').read_bytes()).hexdigest(),probe_parent_executive_sha256=hashlib.sha256(Path('echorescue_nav/room_probe_mission.py').read_bytes()).hexdigest(),probe_sensor_sha256=hashlib.sha256(Path('echorescue_nav/room_probe_sensor.py').read_bytes()).hexdigest(),frozen_flight_parent_sha256=hashlib.sha256(Path('echorescue_nav/room_interval_mapped.py').read_bytes()).hexdigest(),interval_policy_sha256=hashlib.sha256(Path('echorescue_nav/room_map_intervals.py').read_bytes()).hexdigest(),map_manifest_sha256=a.maps_sha256,map_geometry_policy_sha256=hashlib.sha256(Path('echorescue_nav/room_static_prior.py').read_bytes()).hexdigest(),map_forecast_sha256=hashlib.sha256(Path('echorescue_nav/room_map_forecast.py').read_bytes()).hexdigest(),launch_admission_sha256=hashlib.sha256(Path('echorescue_nav/room_interval_launch.py').read_bytes()).hexdigest(),flight_basis='v18',accelerator_binary_sha256=hashlib.sha256(Path('echorescue_nav/_ordered_components.so').read_bytes()).hexdigest(),accelerator_cpp_sha256=hashlib.sha256(Path('echorescue_nav/ordered_components.cpp').read_bytes()).hexdigest(),accelerator_python_sha256=hashlib.sha256(Path('echorescue_nav/ordered_components.py').read_bytes()).hexdigest(),fast_tracker_sha256=hashlib.sha256(Path('echorescue_nav/room_fast_uncertain_tracking.py').read_bytes()).hexdigest(),fast_surface_tracker_sha256=hashlib.sha256(Path('echorescue_nav/room_fast_surface_tracking.py').read_bytes()).hexdigest(),observation_pause_sha256=hashlib.sha256(Path('echorescue_nav/room_observation_pause.py').read_bytes()).hexdigest(),face_memory_sha256=hashlib.sha256(Path('echorescue_nav/room_face_memory.py').read_bytes()).hexdigest(),face_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_interval_safety.py').read_bytes()).hexdigest(),object_owned_parent_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_background_patches_safety.py').read_bytes()).hexdigest(),background_parent_sha256=hashlib.sha256(Path('echorescue_nav/room_background_safety.py').read_bytes()).hexdigest(),background_memory_sha256=hashlib.sha256(Path('echorescue_nav/room_background_memory.py').read_bytes()).hexdigest(),background_parent_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_robust_safety.py').read_bytes()).hexdigest(),background_parent_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_robust_navigation.py').read_bytes()).hexdigest(),robust_provisional_tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_robust_tracking.py').read_bytes()).hexdigest(),jitter_provisional_tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_jitter_tracking.py').read_bytes()).hexdigest(),angular_provisional_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_angular_safety.py').read_bytes()).hexdigest(),angular_provisional_tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_angular_tracking.py').read_bytes()).hexdigest(),temporal_provisional_tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_temporal_tracking.py').read_bytes()).hexdigest(),wall_provisional_tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_wall_tracking.py').read_bytes()).hexdigest(),settled_provisional_tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_settled_tracking.py').read_bytes()).hexdigest(),provisional_parent_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_safety.py').read_bytes()).hexdigest(),provisional_tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_tracking.py').read_bytes()).hexdigest(),reserve_parent_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_reserve_safety.py').read_bytes()).hexdigest(),reserve_parent_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_reserve_navigation.py').read_bytes()).hexdigest(),admission_parent_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_admission_navigation.py').read_bytes()).hexdigest(),admission_parent_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_admission_safety.py').read_bytes()).hexdigest(),stop_on_safety_failure=a.stop_on_safety_failure,admission_forecast_sha256=hashlib.sha256(Path('echorescue_nav/room_admission_forecast.py').read_bytes()).hexdigest(),timed_parent_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_timed_navigation.py').read_bytes()).hexdigest(),timed_parent_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_timed_safety.py').read_bytes()).hexdigest(),timed_forecast_sha256=hashlib.sha256(Path('echorescue_nav/room_timed_forecast.py').read_bytes()).hexdigest(),association_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_associated_safety.py').read_bytes()).hexdigest(),parent_safety_sha256=hashlib.sha256(Path('echorescue_nav/room_coherent_safety.py').read_bytes()).hexdigest(),parent_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_coherent_navigation.py').read_bytes()).hexdigest(),forecast_sha256=hashlib.sha256(Path('echorescue_nav/room_motion_forecast.py').read_bytes()).hexdigest(),hybrid_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_refuge_hybrid_navigation.py').read_bytes()).hexdigest(),tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_surface_tracking.py').read_bytes()).hexdigest(),geometry_provider_sha256=hashlib.sha256(Path('echorescue_nav/room_traffic_world.py').read_bytes()).hexdigest(),base_navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_refuge_navigation.py').read_bytes()).hexdigest(),navigation_sha256=hashlib.sha256(Path('echorescue_nav/room_interval_navigation.py').read_bytes()).hexdigest(),control_adapter_sha256=hashlib.sha256(Path('echorescue_nav/room_refuge_hybrid_control.py').read_bytes()).hexdigest(),safety_sha256=hashlib.sha256(Path('echorescue_nav/room_interval_safety.py').read_bytes()).hexdigest(),test_adapter_sha256=hashlib.sha256(Path('echorescue_nav/room_uncertain_world.py').read_bytes()).hexdigest(),room_world_sha256=hashlib.sha256(Path('echorescue_nav/room_world.py').read_bytes()).hexdigest(),mission_kind='room-traffic-raw-caution-v33',dependency_sha256=protocol['source_sha256'],protocol_sha256=protocol_sha,profile=a.profile,family=a.family,seed=a.seed,count=a.count,beacon=a.beacon,backend=a.backend,model_sha256=frozen['model_sha256'],executive_sha256=hashlib.sha256(Path('echorescue_nav/room_raw_caution_mission.py').read_bytes()).hexdigest(),runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest());result_file=a.output/'mission-results.json'
 if (a.output/'mission-identity.json').exists():
  if not a.resume or json.loads((a.output/'mission-identity.json').read_text())!=identity:raise ValueError('Use a fresh mission directory or --resume with the exact identity')
 atomic_json(a.output/'mission-identity.json',identity);rows=json.loads(result_file.read_text()) if result_file.exists() else [];done={(r['seed'],r['beacon_present']) for r in rows}
 for seed in range(a.seed,a.seed+a.count):
  for present in ([True,False] if a.beacon=='both' else [a.beacon=='present']):
   if (seed,present) in done:continue
   server=None;env=None;run_id=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'-'+str(os.getpid());base=dict(schema='echorescue.neural-navigation.v1',run_id=run_id,mission='room-traffic-search-return',backend=a.backend+'_simulation',model=model_dir.name,model_sha256=frozen['model_sha256'],profile=a.profile,family=a.family,seed=seed,layout_variant=layout(seed).get('evaluation',{'variant':'clear'})['variant'],scope='Experimental moving-occupant room mission; measured motion guard, trusted horizontal coverage, measured-path return and synthetic beacon');path=[]
   def observer(sample,info,executive):
    path.append(sample['position']);atomic_json(telemetry/'latest.json',dict(base,state='running',mission_phase=executive.phase,telemetry=sample,path=path,info=info,updated_at=time.time()))
   try:
    if a.backend=='cpu':
     from echorescue_nav.room_responsive_probe_sensor import make_env as room_env
     env=room_env()
    else:
     from echorescue_nav.room_uncertain_world import generate_world,native_env
     world=a.output/f'rooms_{seed}_{int(present)}.sdf';generate_world(world,seed)
     with world.with_suffix('.log').open('w') as log:server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
     time.sleep(2);env=native_env(world.with_suffix('.json'))
    from echorescue_nav.room_static_prior import load_manifest
    prior=load_manifest(a.maps,a.maps_sha256,seed);env.declared_static_prior=prior
    from echorescue_nav.room_refuge_hybrid_control import install
    install(env,a.backend)
    mission_steps=[0];unwrapped_step=env.step
    def counted_mission_step(*args,**kwargs):
     mission_steps[0]+=1;return unwrapped_step(*args,**kwargs)
    env.step=counted_mission_step
    early_stop=[None]
    if a.stop_on_safety_failure:
     physical_step=env.step
     def checked_step(action):
      obs,reward,term,trunc,info=physical_step(action)
      if not env.shield.certified and env.shield.gate.mode not in ['stale','reacquire']:
       early_stop[0]='first_uncertified_admission';trunc=True
      return obs,reward,term,trunc,info
     env.step=checked_step
    reset_calls=[0];original_reset=env.reset
    def counted_reset(*args,**kwargs):
     reset_calls[0]+=1;answer=original_reset(*args,**kwargs);mission_steps[0]=0;return answer
    env.reset=counted_reset
    row=execute(env,model,seed,present,observer=observer);assert reset_calls[0]==1;row['static_map_record']=dict(map_id=prior.map_id,sha256=prior.sha256,boxes=prior.boxes.tolist());row['operating_envelope']='surveyed immutable static map; world-aligned orientation; measured translation registration';row['reset_count']=reset_calls[0];row['mission_step_calls']=mission_steps[0];row['early_stop_reason']=early_stop[0];row['evaluation_scene']=layout(seed).get('evaluation',{'variant':'clear'});row.update(profile=a.profile,family=a.family,backend=a.backend);rows.append(row);atomic_json(result_file,rows)
    report=dict(base,state='not_admitted' if row['preflight_refused'] else ('completed' if row['passed'] else 'failed'),mission_phase=row['phase'],telemetry=row['samples'][-1],path=[s['position'] for s in row['samples']],info={k:row[k] for k in ['success','collision','returned','settled','beacon_found','search_completed']},updated_at=time.time(),passed=row['passed'],contract_audit=row['contract_audit'],samples=row['samples']);atomic_json(telemetry/(run_id+'.json'),report);report.pop('samples');atomic_json(telemetry/'latest.json',report)
    print(json.dumps({k:row[k] for k in ['seed','beacon_present','passed','collision','phase','aborted','steps','home_error_m','mission_started','preflight_refused','mission_step_calls']}),flush=True)
   except BaseException as error:
    atomic_json(telemetry/'latest.json',dict(base,state='error',error=str(error),updated_at=time.time()));raise
   finally:
    if env is not None:env.close()
    if server is not None:
     server.terminate()
     try:server.wait(timeout=8)
     except subprocess.TimeoutExpired:server.kill();server.wait()
 return 0 if all(r['passed'] for r in rows) else 1
if __name__=='__main__':raise SystemExit(main())
