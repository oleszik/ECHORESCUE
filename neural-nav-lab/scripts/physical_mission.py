"""Fresh native-physics trials, sensor-built maps, no evaluator route inputs."""
import argparse,json,subprocess,time,hashlib
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from echorescue_nav.outage_safety import RecoveryAgent as RobustAgent
from echorescue_nav.conflict_scenes import FAMILIES
from echorescue_nav.mission_native import generate_mission_world,MissionNearNative,MissionDynamicNative
from echorescue_nav.evasive_env import EvasiveNativeEnv as PhysicalPredictiveEnv
from echorescue_nav.conflict_native import ConflictNativeEnv as LegacyEnv
from echorescue_nav.robust_artifacts import verify_candidate
from echorescue_nav.training import recover,atomic_json
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.evasive_audit import audit,verify_frozen
from echorescue_nav.geometry import swept_collision



def main():
 p=argparse.ArgumentParser();p.add_argument('--profile',choices=['near','v6'],default='near');p.add_argument('--controller',choices=['v15'],default='v15');p.add_argument('--model',default='models/planner_ppo_v10/model.zip');p.add_argument('--resume',action='store_true');p.add_argument('--root',required=True);p.add_argument('--seed',type=int,default=16020000000);p.add_argument('--count',type=int,default=1);p.add_argument('--families',nargs='+',default=None);a=p.parse_args();a.families=a.families or (list(FAMILIES) if a.profile=='near' else ['doorway','double_crossing']);root=Path(a.root);root.mkdir(parents=True,exist_ok=True)
 import fcntl,os
 _lock=(root/'worker.lock').open('w');fcntl.flock(_lock,fcntl.LOCK_EX)
 _lock.write(str(os.getpid()));_lock.flush()
 if (root/'results.json').exists() and not a.resume:raise ValueError('Use a fresh directory or explicit --resume')
 if a.seed>=24000000000:
  from echorescue_nav.mission_audit import verify_frozen as verify_return
  verify_return()
 torch.set_num_threads(2)
 verify_candidate(a.model);model=PPO.load(a.model,device='cpu')
 identity=dict(evaluator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),seed=a.seed,count=a.count,families=a.families,model_sha256=hashlib.sha256(Path(a.model).read_bytes()).hexdigest() if a.model else 'latest:'+a.run)
 identity['profile']='mission-v15';identity['scene_profile']=a.profile;identity['controller']=a.controller;identity['source']={str(name):hashlib.sha256(name.read_bytes()).hexdigest() for name in list(Path('echorescue_nav').glob('conflict*.py'))+list(Path('echorescue_nav').glob('return*.py'))+list(Path('echorescue_nav').glob('escape*.py'))+list(Path('echorescue_nav').glob('evasive*.py'))+list(Path('echorescue_nav').glob('mission*.py'))}
 if (root/'identity.json').exists() and json.loads((root/'identity.json').read_text())!=identity:raise ValueError('Resume configuration mismatch')
 atomic_json(root/'identity.json',identity)
 rows=json.loads((root/'results.json').read_text()) if (root/'results.json').exists() else []
 done={(r['family'],r['seed']) for r in rows}
 for family in a.families:
  for seed in range(a.seed,a.seed+a.count):
   if (family,seed) in done:continue
   world=root/f'{family}_{seed}.sdf';generate_mission_world(world,a.profile,family,seed)
   with world.with_suffix('.log').open('w') as log:
    server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
   env=None
   try:
    time.sleep(2);env=(MissionNearNative if a.profile=='near' else MissionDynamicNative)(world.with_suffix('.json'),backup=True);env.max_steps=1200
    obs,_=env.reset(seed=seed);agent=RobustAgent(model);trace=[];length=0.;start=time.monotonic();latencies=[];max_age=0.;max_error=0.;max_gap=0.
    for _ in range(env.max_steps):
     echo_age=env.echo_age;echo_stamp=env.echo_frame.stamp;echo_valid=valid_frame(env.echo_frame);before=env.pos.copy();age=env.sensor_age;control_stamp=env.frame.stamp;control_valid=valid_frame(env.frame);max_gap=max(max_gap,env.alignment_gap);max_age=max(max_age,age);max_error=max(max_error,float(np.linalg.norm(env.pos-env.estimated_pos)));t=time.monotonic()
     action=agent.act(obs,env.estimated_pos,env.control_goal,env.frame,age)
     latencies.append(time.monotonic()-t)
     obs,_,term,trunc,info=env.step(action);length+=np.linalg.norm(env.pos-before)
     max_age=max(max_age,env.sensor_age);max_error=max(max_error,info['pose_error']);max_gap=max(max_gap,env.alignment_gap)
     with env.lock:actor_velocities=[[env.mover_odom[i].twist.linear.x,env.mover_odom[i].twist.linear.y,env.mover_odom[i].twist.linear.z] for i in range(len(env.movers))]
     trace.append(dict(mode=getattr(env.shield,'emergency_mode','normal') if getattr(env.shield,'emergency_mode','normal')!='normal' else info['backup_mode'],echo_age=echo_age,echo_stamp=echo_stamp,echo_valid=bool(echo_valid),frame_stamp=env.frame.stamp,mission_phase='survey_hold' if env.dynamic_time<env.scene['survey_hold_s'] else 'navigate',simulation_time=env.dynamic_time,actor_velocities=actor_velocities,return_interventions=getattr(env.shield,'return_interventions',0),return_best_effort=getattr(env.shield,'return_best_effort',0),return_margin=float(getattr(env.shield,'return_margin',0)),return_tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),count=q.count,stamp=q.stamp,static=bool(env.shield.return_tracker.is_static(q))) for q in getattr(getattr(env.shield,'return_tracker',None),'tracks',[])],position=env.pos.tolist(),goal_distance=info['distance'],control_sensor_age=age,control_frame_stamp=control_stamp,control_frame_valid=bool(control_valid),estimated_position=env.estimated_pos.tolist(),yaw=info['yaw'],mover_positions=[p.tolist() for p in env.mover_positions],control_action=action.tolist(),safe_command=env.shield.last_command.tolist()))
     if term or trunc:break
    hover={}
    if info['success']:
     hold_start=env.pos.copy();env.publisher.publish(env.Twist());env._advance(500);env._sync()
     hover=dict(displacement_m=float(np.linalg.norm(env.pos-hold_start)),speed_m_s=float(np.linalg.norm(env.velocity)),goal_distance_m=float(np.linalg.norm(env.goal-env.pos)),collision=bool(env.contacts or swept_collision(hold_start,env.pos,env.boxes,.22)))
    info.update(max_motion_error=env.max_motion_error,max_mover_displacement=env.max_mover_displacement,mover_displacements=env.mover_displacements.copy())
    row=dict(backup=True,controller=a.controller,trace_audit_passed=audit(trace,True)['passed'],contract_audit=audit(trace,True),policy_switches=getattr(agent,'policy_switches',0),cleared_voxels=getattr(agent.planner,'cleared',0),max_pose_alignment_gap=max_gap,max_sensor_age=max_age,max_pose_error=max_error,hover=hover,family=family,seed=seed,model_steps=model.num_timesteps,path_length=float(length),replans=agent.planner.replans,map_updates=agent.planner.map_updates,seconds=time.monotonic()-start,mean_control_ms=float(np.mean(latencies)*1000),p95_control_ms=float(np.percentile(latencies,95)*1000),trace=trace,**info)
    rows.append(row);print(json.dumps({k:v for k,v in row.items() if k!='trace'}),flush=True)
   finally:
    if env is not None:env.close()
    server.terminate()
    try:server.wait(timeout=8)
    except subprocess.TimeoutExpired:server.kill();server.wait()
   atomic_json(root/'results.json',rows)
 print('Physical detour evaluation complete',flush=True)


if __name__=='__main__':main()
