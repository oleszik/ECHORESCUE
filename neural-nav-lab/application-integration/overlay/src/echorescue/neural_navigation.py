"""Optional, simulation-only bridge to the separately qualified neural controller."""
from __future__ import annotations
import argparse
import hashlib
import fcntl
import json
import os
import re
import signal
from pathlib import Path
import subprocess
import time
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
LAB = ROOT / 'projects/neural_navigation'
OUTPUT = ROOT / 'artifacts/neural-navigation'

def mission_default_is_multi(lab: Path = LAB) -> bool:
    """Enable the new default only for an intact, complete passing holdout."""
    try:
        names=['experiments/multi_area_holdout_1/verdict.json','experiments/multi_area_holdout_1/protocol.json']
        manifest=json.loads((lab/'artifact_manifest.json').read_text())
        for name in names:
            if hashlib.sha256((lab/name).read_bytes()).hexdigest()!=manifest[name]:return False
        verdict=json.loads((lab/names[0]).read_text());protocol=json.loads((lab/names[1]).read_text())
        if not (verdict['complete'] and verdict['promotion_ready'] and verdict['recorded']==40 and verdict['successful']==40 and verdict['collisions']==0 and len(verdict['cases'])==40 and all(c['passed'] for c in verdict['cases'])):return False
        if verdict['protocol_sha256']!=manifest[names[1]]:return False
        for name,expected in protocol['source_sha256'].items():
            if hashlib.sha256((lab/name).read_bytes()).hexdigest()!=expected:return False
        return True
    except (OSError,ValueError,KeyError,TypeError):return False

def read_status(root: Path = ROOT) -> dict[str, Any]:
    lab = root / 'projects/neural_navigation'
    try:
        selector = json.loads((lab / 'models/qualified_default.json').read_text())
        model = (lab / selector['model_dir']).resolve()
        if not model.is_relative_to((lab / 'models').resolve()):
            raise ValueError('Model path leaves lab')
        card = json.loads((model / 'candidate.json').read_text())
        available = card['status'] == 'passed_simulation_release_gates' and card.get('runtime') == 'mission_v15'
        result: dict[str, Any] = dict(available=available,release=card['release'],model=model.name,model_sha256=card['model_sha256'],qualification=card['qualification'],scope=card['scope'],runtime_integrity='Verified by worker before each run')
    except (OSError, ValueError, KeyError) as error:
        return dict(available=False,error=str(error),run=None)
    try:
        result['mission_qualification']=json.loads((lab/'experiments/search_return_2/verdict.json').read_text())
    except FileNotFoundError:
        result['mission_qualification']=dict(status='evaluation_pending')
    except (OSError,ValueError):
        result['mission_qualification']=dict(status='evidence_unavailable')
    try:
        clutter=json.loads((lab/'experiments/room_clutter_holdout_1/verdict.json').read_text())
        result['room_clutter_qualification']={key:clutter[key] for key in ['complete','passed','recorded','expected','successful','collisions']}
    except (OSError,ValueError,KeyError,TypeError):result['room_clutter_qualification']=None
    try:
        revised=json.loads((lab/'experiments/room_recovery_holdout_1/verdict.json').read_text())
        result['room_recovery_qualification']={key:revised[key] for key in ['complete','passed','recorded','expected','successful','collisions']}
    except (OSError,ValueError,KeyError,TypeError):result['room_recovery_qualification']=None
    result['default_mission']='three-area' if mission_default_is_multi(lab) else 'single-area'
    try:
        run = json.loads((root / 'artifacts/neural-navigation/latest.json').read_text())
        if run.get('schema') != 'echorescue.neural-navigation.v1':
            raise ValueError('Unsupported neural telemetry schema')
        age = max(0., time.time()-float(run['updated_at']))
        result['run'] = dict(run,telemetry_age_s=age,stale=run['state']=='running' and age>10)
    except FileNotFoundError:
        result['run'] = None
    except (OSError, ValueError, KeyError) as error:
        result['run'] = dict(state='unavailable',error=str(error))
    return result

def read_history(root: Path = ROOT) -> dict[str, Any]:
    """Read only completed application telemetry with a constrained run identity."""
    try:
        folder=root/'artifacts/neural-navigation'
        latest=json.loads((folder/'latest.json').read_text())
        run_id=latest['run_id']
        if not re.fullmatch(r'[0-9]{8}T[0-9]{6}-[0-9]+',run_id):
            raise ValueError('Invalid run identity')
        if latest['state'] not in ['completed','failed']:
            return dict(run_id=run_id,samples=[])
        data=json.loads((folder/(run_id+'.json')).read_text())
        if data['run_id']!=run_id or data['schema']!='echorescue.neural-navigation.v1':
            raise ValueError('History identity mismatch')
        return dict(run_id=run_id,samples=data['samples'])
    except (OSError, ValueError, KeyError) as error:
        return dict(samples=[],error=str(error))

def verify_bridge(lab: Path = LAB) -> None:
    """Refuse altered application workers; full model/source checks run in worker."""
    manifest = json.loads((lab / 'artifact_manifest.json').read_text())
    for name in ['scripts/application_bridge.py','scripts/gazebo_qualified_live.py']:
        if hashlib.sha256((lab / name).read_bytes()).hexdigest() != manifest[name]:
            raise ValueError('Installed integration file changed: '+name)

def main(argv: list[str] | None = None) -> None:
    p=argparse.ArgumentParser(description='EchoRescue qualified single-drone simulation')
    p.add_argument('command',choices=['status','run','watch','mission'])
    p.add_argument('--profile',choices=['static','v6','v7','v8','v9','near'],default='v6')
    p.add_argument('--family')
    p.add_argument('--seed',type=int)
    p.add_argument('--backend',choices=['cpu','native'],default='cpu')
    mission_mode=p.add_mutually_exclusive_group()
    mission_mode.add_argument('--multi-area',action='store_true')
    mission_mode.add_argument('--single-area',dest='multi_area',action='store_false')
    p.set_defaults(multi_area=None)
    p.add_argument('--room-recovery',action='store_true')
    p.add_argument('--room-exploration',action='store_true')
    p.add_argument('--gazebo-window',action='store_true')
    p.add_argument('--beacon',choices=['present','absent'],default='present')
    a=p.parse_args(argv)
    if a.multi_area is None and a.command!='mission':a.multi_area=False
    if a.seed is None:a.seed=25000000000 if a.command=='mission' else 23040000000
    if a.room_recovery and (a.command!='mission' or a.multi_area or a.room_exploration or a.profile!='v6'):p.error('Revised static-room recovery requires its own v6 mission mode')
    if a.room_exploration and a.profile!='v6':p.error('Room exploration uses its dedicated v6 static adapter')
    if a.room_exploration and (a.command!='mission' or a.multi_area):p.error('Room exploration requires its own mission mode')
    if a.multi_area and a.command!='mission':p.error('Multi-area requires a mission')
    if a.gazebo_window and (a.command!='mission' or a.backend!='native'):p.error('Live Gazebo window requires a native mission')
    if a.command=='status':
        print(json.dumps(read_status(),indent=2));return
    status=read_status()
    if not status['available']:
        raise SystemExit('Qualified neural release unavailable: '+str(status.get('error','release gates missing')))
    verify_bridge()
    python=LAB/'.venv/bin/python'
    if not python.is_file():
        raise SystemExit('Neural lab Python environment is missing')
    catalog=json.loads((LAB/'experiments/simulation_release_1/frozen.json').read_text())['cpu']
    families=['clear','clutter'] if a.room_recovery else ['rooms'] if a.room_exploration else catalog[a.profile]['families']
    family=a.family or ('clutter' if a.room_recovery else 'rooms' if a.room_exploration else 'crossing_loss' if a.profile=='near' else 'doorway' if a.profile=='v6' else families[0])
    if family not in families:
        p.error('Choose a family from: '+', '.join(families))
    env=dict(os.environ,PYTHONPATH=str(LAB))
    if a.command=='mission':
        if a.profile not in ['near','v6']:p.error('Search-return supports v6 and near profiles')
        if a.multi_area is None:a.multi_area=(a.profile,family) in [('v6','doorway'),('near','crossing_loss')] and mission_default_is_multi()
        manifest=json.loads((LAB/'artifact_manifest.json').read_text())
        for name in ['scripts/search_return_mission.py','echorescue_nav/search_return.py']:
            if hashlib.sha256((LAB/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed mission file changed: '+name)
        if a.room_recovery:
            for name in ['scripts/room_recovery_mission.py','scripts/room_recovery_live.py','echorescue_nav/room_recovery.py','echorescue_nav/room_static_safety.py','echorescue_nav/room_clutter_world.py']:
                if hashlib.sha256((LAB/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed revised room candidate changed: '+name)
        if a.room_exploration:
            for name in ['scripts/room_exploration_mission.py','echorescue_nav/room_exploration.py','echorescue_nav/room_world.py','scripts/room_exploration_live.py']:
                if hashlib.sha256((LAB/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed room exploration source changed: '+name)
        if a.multi_area:
            for name in ['scripts/multi_area_mission.py','echorescue_nav/multi_area.py','scripts/multi_area_live.py']:
                if hashlib.sha256((LAB/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed multi-area source changed: '+name)
        if a.gazebo_window:
            for name in ['scripts/search_return_live.py','echorescue_nav/mission_gui.py','gui_mission_view/build/libEchoMissionView.so']:
                if hashlib.sha256((LAB/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed mission viewer changed: '+name)
        output=OUTPUT/'missions'/str(time.time_ns())
        runner=('scripts/multi_area_live.py' if a.gazebo_window else 'scripts/multi_area_mission.py') if a.multi_area else ('scripts/search_return_live.py' if a.gazebo_window else 'scripts/search_return_mission.py')
        if a.room_exploration:runner='scripts/room_exploration_live.py' if a.gazebo_window else 'scripts/room_exploration_mission.py'
        if a.room_recovery:runner='scripts/room_recovery_live.py' if a.gazebo_window else 'scripts/room_recovery_mission.py'
        command=[str(python),runner,'--profile',a.profile,'--family',family,'--seed',str(a.seed),'--beacon',a.beacon,'--backend',a.backend,'--output',str(output),'--telemetry',str(OUTPUT)]
        if a.backend=='native':
            env['GZ_PARTITION']='echorescue_application_mission_'+str(os.getpid())
            command=['bash','-c','source /opt/ros/lyrical/setup.bash; export PYTHONPATH="$1:$PYTHONPATH"; shift; exec "$@"','echorescue-mission',str(LAB)]+command
    elif a.command=='watch':
        if a.profile not in ['near','v6'] or (a.profile=='v6' and family not in ['doorway','double_crossing']):
            p.error('Native viewing supports near cases and v6 doorway/double_crossing')
        env['QT_QPA_PLATFORM']='xcb';env['GZ_PARTITION']='echorescue_application_neural_'+str(os.getpid())
        # Arguments are passed positionally, never interpolated into shell code.
        command=['bash','-c','source /opt/ros/lyrical/setup.bash; export PYTHONPATH="$1:$PYTHONPATH"; exec "$2" scripts/gazebo_qualified_live.py "${@:3}"','echorescue-neural',str(LAB),str(python),'--profile',a.profile,'--family',family,'--seed',str(a.seed)]
    else:
        command=[str(python),'scripts/application_bridge.py','--profile',a.profile,'--family',family,'--seed',str(a.seed),'--output',str(OUTPUT)]
    view_lock=None
    if a.command=='watch':
        OUTPUT.mkdir(parents=True,exist_ok=True)
        view_lock=(OUTPUT/'native-view.lock').open('w')
        try:fcntl.flock(view_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise SystemExit('An application Gazebo viewer is already active')
    try:
        process=subprocess.Popen(command,cwd=LAB,env=env)
        try:code=process.wait()
        except KeyboardInterrupt:
            if process.poll() is None:process.send_signal(signal.SIGINT)
            try:
                stopped_code=process.wait(timeout=15)
                if a.gazebo_window and stopped_code==0:return
            except subprocess.TimeoutExpired:
                process.terminate();process.wait(timeout=5)
            raise SystemExit(130)
    except OSError as error:
        raise SystemExit('Unable to start neural simulation: '+str(error)) from error
    finally:
        if view_lock is not None:view_lock.close()
    if code:raise SystemExit(code)

if __name__=='__main__':main()
