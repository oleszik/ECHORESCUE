"""Application-side observer/runner for the immutable Simulation Release 1.0.

Only this worker imports ML dependencies. The application remains dependency-free.
No vehicle, MAVLink, ROS flight command or privileged actor geometry is consumed.
"""
import argparse,fcntl,hashlib,json,os,time,traceback
from pathlib import Path
from datetime import datetime,timezone
from echorescue_nav.training import atomic_json

def run(args):
    import numpy as np,torch
    from stable_baselines3 import PPO
    from echorescue_nav.qualified_model import selected_card
    from echorescue_nav.mission_audit import verify_frozen,audit
    from echorescue_nav.mission_env import make_env
    from echorescue_nav.outage_safety import RecoveryAgent
    from echorescue_nav.robust_sensing import valid_frame
    root=Path(__file__).resolve().parents[1];f=verify_frozen();path,card=selected_card()
    if card['runtime_kind']!='mission':raise ValueError('Application integration requires the qualified Simulation Release 1.0')
    torch.set_num_threads(1);model=PPO.load(path/'model.zip',device='cpu');env=make_env(args.profile,args.family);trace=[];samples=[];start=time.monotonic();latest=args.output/'latest.json';run_id=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'-'+str(os.getpid())
    base=dict(schema='echorescue.neural-navigation.v1',run_id=run_id,backend='cpu_simulation',model=path.name,model_sha256=f['model_sha256'],profile=args.profile,family=args.family,seed=args.seed,scope=card['scope'],worker_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    def publish(state,info):
        frame=env.frame;good=np.isfinite(frame.ranges)&(frame.ranges>.05)&(frame.ranges<9.9)
        hits=frame.position+frame.rays[good]*frame.ranges[good,None]
        echo=env.echo_frame;eg=np.isfinite(echo.ranges)&(echo.ranges>.05)&(echo.ranges<9.9)
        echoes=echo.position+echo.rays[eg]*echo.ranges[eg,None]
        mode=env.shield.emergency_mode if env.shield.emergency_mode!='normal' else env.shield.backup_mode
        # This is an observer of measured data. No env.boxes or mover poses.
        route=[] if env.sensor_age>.35 or env.shield.gate.mode in ['stale','reacquire'] else [p.tolist() for p in agent.planner.path]
        sample=dict(step=env.steps,position=env.estimated_pos.tolist(),goal=env.goal.tolist(),route=route,lidar_hits=hits[::max(1,len(hits)//300)].tolist(),acoustic_hits=echoes.tolist(),sensor_age_s=float(env.sensor_age),echo_age_s=float(env.echo_age),safe_command=env.shield.last_command.tolist(),safety_mode=mode,recovery_mode=env.shield.gate.mode,distance_m=float(np.linalg.norm(env.estimated_pos-env.goal)),wall_time_s=time.time())
        samples.append(sample);out=dict(base,state=state,telemetry=sample,path=[p['position'] for p in samples],info=info,updated_at=time.time(),elapsed_s=time.monotonic()-start)
        atomic_json(latest,out);return out
    try:
        obs,info=env.reset(seed=args.seed);agent=RecoveryAgent(model);publish('running',info)
        for _ in range(env.max_steps):
            age=env.sensor_age;stamp=env.frame.stamp;valid=valid_frame(env.frame);ea=env.echo_age;ev=valid_frame(env.echo_frame)
            action=agent.act(obs,env.estimated_pos,env.control_goal if hasattr(env,'control_goal') else env.goal,env.frame,age)
            if args.profile=='static':action*=.5
            obs,_,term,trunc,info=env.step(action);mode=env.shield.emergency_mode if env.shield.emergency_mode!='normal' else env.shield.backup_mode
            trace.append(dict(control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_valid=bool(ev),mode=mode,safe_command=env.shield.last_command.tolist()))
            if env.steps%2==0 or term or trunc:publish('running',info)
            if term or trunc:break
        contract=audit(trace);passed=bool(info['success'] and not info['collision'] and contract['passed']);out=publish('completed' if passed else 'failed',info);out.update(contract_audit=contract,passed=passed,samples=samples,control_trace=trace)
        atomic_json(args.output/(run_id+'.json'),out);out.pop('samples');out.pop('control_trace');atomic_json(latest,out)
        print(json.dumps(dict(run_id=run_id,passed=passed,success=info['success'],collision=info['collision'],steps=info['steps'],contract_audit=contract,result=str(args.output/(run_id+'.json')))),flush=True);return 0 if passed else 1
    except BaseException as error:
        atomic_json(latest,dict(base,state='error',updated_at=time.time(),error=str(error)));raise
    finally:env.close()

def main():
    p=argparse.ArgumentParser();p.add_argument('--profile',choices=['static','v6','v7','v8','v9','near'],default='v6');p.add_argument('--family',default='doorway');p.add_argument('--seed',type=int,default=23040000000);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output=a.output.absolute();a.output.mkdir(parents=True,exist_ok=True)
    with (a.output/'worker.lock').open('w') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise SystemExit('A neural-navigation application run is already active')
        raise SystemExit(run(a))
if __name__=='__main__':main()
