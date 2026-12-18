"""Local dashboard ownership of simulator jobs; never aircraft control."""
from __future__ import annotations
import fcntl
import hashlib
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import threading
import time
from typing import Any, TextIO
from echorescue.neural_navigation import read_status,verify_bridge,mission_default_is_multi

CASES={'rooms_recovery':('v6','clutter'),'rooms':('v6','rooms'),'doorway':('v6','doorway'),'double_crossing':('v6','double_crossing'),'crossing_loss':('near','crossing_loss')}

def validate_settings(data: Any) -> dict[str, Any]:
    if not isinstance(data,dict) or set(data)-{'scenario','backend','beacon','seed','gazebo_window','multi_area'}:
        raise ValueError('Choose a scenario, backend, beacon setting and seed')
    result=dict(scenario=data.get('scenario','doorway'),backend=data.get('backend','cpu'),beacon=data.get('beacon','present'),seed=data.get('seed',25000000000),gazebo_window=data.get('gazebo_window',False),multi_area=data.get('multi_area',False))
    if not all(isinstance(result[k],str) for k in ['scenario','backend','beacon']):raise ValueError('Unsupported simulation setting')
    if result['scenario'] not in CASES or result['backend'] not in ['cpu','native'] or result['beacon'] not in ['present','absent']:
        raise ValueError('Unsupported simulation setting')
    if type(result['seed']) is not int or not 0<=result['seed']<=9007199254740991:
        raise ValueError('Seed must be an integer from 0 to 9007199254740991')
    if type(result['multi_area']) is not bool:raise ValueError('Multi-area must be a boolean')
    if type(result['gazebo_window']) is not bool or (result['gazebo_window'] and result['backend']!='native'):raise ValueError('Live Gazebo window requires the native backend')
    if result['scenario'] in ['rooms','rooms_recovery'] and result['multi_area']:raise ValueError('Room exploration has its own coverage mission')
    if result['backend']=='native' and result['scenario']=='double_crossing':
        raise ValueError('Native mission qualification covers doorway and crossing with LiDAR outage')
    return result

class SimulationControls:
    def __init__(self,root:Path,enabled:bool=True) -> None:
        self.root=Path(root);self.enabled=enabled;self.token=secrets.token_urlsafe(32);self.lock=threading.RLock();self.job:dict[str,Any]|None=None;self.process:subprocess.Popen|None=None;self.claim:TextIO|None=None;self.thread:threading.Thread|None=None;self.closed=False
    def snapshot(self) -> dict[str,Any]:
        with self.lock:
            external=False
            worker=self.root/'artifacts/neural-navigation/worker.lock'
            if self.process is None and worker.exists():
                try:
                    with worker.open('r') as handle:fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:external=True
            job=dict(self.job) if self.job else None
            if job and self.process is not None and job['settings'].get('gazebo_window') and job['state']=='running':
                try:
                    view=json.loads((self.root/'artifacts/neural-navigation/gazebo-view.json').read_text())
                    if view['updated_at']>=job['started_at'] and view['state']=='inspection':job['state']='viewing'
                except (OSError,ValueError,KeyError):pass
            return dict(external_active=external,enabled=self.enabled and not self.closed,token=self.token,active=self.process is not None,job=job)
    def _save(self) -> None:
        assert self.job is not None
        p=self.root/'artifacts/neural-navigation/dashboard-jobs'/self.job['id']/'job.json';p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(self.job,indent=2)+'\n');tmp.replace(p)
    def start(self,data:Any) -> dict[str,Any]:
        if isinstance(data,dict) and 'multi_area' not in data:data=dict(data,multi_area=data.get('scenario','doorway') in ['doorway','crossing_loss'] and mission_default_is_multi(self.root/'projects/neural_navigation'))
        settings=validate_settings(data)
        with self.lock:
            if not self.enabled or self.closed:raise PermissionError('Simulation controls are available only on a local dashboard')
            if self.process is not None:raise RuntimeError('A dashboard simulation is already active')
            status=read_status(self.root)
            if not status['available'] or status.get('mission_qualification',{}).get('status')!='passed_assigned_zone_mission_gates':raise RuntimeError('The qualified mission release is unavailable')
            lab=self.root/'projects/neural_navigation';verify_bridge(lab);manifest=json.loads((lab/'artifact_manifest.json').read_text())
            for name in ['scripts/search_return_mission.py','echorescue_nav/search_return.py']:
                if hashlib.sha256((lab/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed mission source changed')
            if settings['scenario']=='rooms_recovery':
                for name in ['scripts/room_recovery_mission.py','scripts/room_recovery_live.py','echorescue_nav/room_recovery.py','echorescue_nav/room_static_safety.py','echorescue_nav/room_clutter_world.py']:
                    if hashlib.sha256((lab/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed revised room candidate changed')
            if settings['scenario']=='rooms':
                for name in ['scripts/room_exploration_mission.py','echorescue_nav/room_exploration.py','echorescue_nav/room_world.py','scripts/room_exploration_live.py']:
                    if hashlib.sha256((lab/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed room exploration source changed')
            if settings['multi_area']:
                for name in ['scripts/multi_area_mission.py','echorescue_nav/multi_area.py','scripts/multi_area_live.py']:
                    if hashlib.sha256((lab/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed multi-area source changed')
            if settings['gazebo_window']:
                for name in ['scripts/search_return_live.py','echorescue_nav/mission_gui.py','gui_mission_view/build/libEchoMissionView.so']:
                    if hashlib.sha256((lab/name).read_bytes()).hexdigest()!=manifest[name]:raise ValueError('Installed mission viewer changed')
            output=self.root/'artifacts/neural-navigation';output.mkdir(parents=True,exist_ok=True);claim=(output/'dashboard-controller.lock').open('w')
            try:
                fcntl.flock(claim,fcntl.LOCK_EX|fcntl.LOCK_NB)
                with (output/'worker.lock').open('a') as worker:
                    fcntl.flock(worker,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:
                claim.close();raise RuntimeError('A simulation is already running outside this dashboard')
            job_id=str(time.time_ns())+'-'+secrets.token_hex(3);folder=output/'dashboard-jobs'/job_id;folder.mkdir(parents=True)
            self.job=dict(id=job_id,state='starting',settings=settings,started_at=time.time(),finished_at=None,exit_code=None,log=str((folder/'simulation.log').relative_to(self.root)))
            try:
                previous=json.loads((output/'latest.json').read_text()).get('run_id')
            except (OSError,ValueError):previous=None
            profile,family=CASES[settings['scenario']];command=[sys.executable,'-m','echorescue.cli','neural','mission','--profile',profile,'--family',family,'--backend',settings['backend'],'--beacon',settings['beacon'],'--seed',str(settings['seed'])]
            if settings['scenario']=='rooms_recovery':command.append('--room-recovery')
            if settings['scenario']=='rooms':command.append('--room-exploration')
            command.append('--multi-area' if settings['multi_area'] else '--single-area')
            if settings['gazebo_window']:command.append('--gazebo-window')
            try:
                with (folder/'simulation.log').open('wb') as log:
                    self.process=subprocess.Popen(command,cwd=self.root,env=dict(os.environ,PYTHONPATH=str(self.root/'src')),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            except BaseException:
                claim.close();self.job['state']='failed';self.job['finished_at']=time.time();self._save();raise
            self.claim=claim;self.job['state']='running';self._save();self.thread=threading.Thread(target=self._monitor,args=(self.process,previous),daemon=True);self.thread.start();return self.snapshot()
    def _monitor(self,process:subprocess.Popen,previous:str|None) -> None:
        code=process.wait()
        with self.lock:
            assert self.job is not None
            stopped=self.job['state']=='stopping'
            if not stopped and code!=0:
                try:
                    last=json.loads((self.root/'artifacts/neural-navigation/latest.json').read_text())
                    stopped=last.get('state')=='cancelled' and last.get('run_id')!=previous and last.get('updated_at',0)>=self.job['started_at']
                except (OSError,ValueError):pass
        if stopped:
            # Finish cleanup of this owned process group, including a native
            # server that did not finish its Python finally block.
            try:os.killpg(process.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            time.sleep(.2)
            try:os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            latest=self.root/'artifacts/neural-navigation/latest.json'
            try:
                data=json.loads(latest.read_text())
                if data.get('run_id')!=previous and data.get('state')!='completed':
                    data.update(state='cancelled',updated_at=time.time(),error='Stopped from the dashboard');tmp=latest.with_suffix('.control.tmp');tmp.write_text(json.dumps(data)+'\n');tmp.replace(latest)
            except (OSError,ValueError):pass
        with self.lock:
            assert self.job is not None
            self.job.update(state='completed' if code==0 or self.job.get('closing_completed_view',False) else 'stopped' if stopped else 'failed',finished_at=time.time(),exit_code=code);self._save();self.process=None
            if self.claim:self.claim.close();self.claim=None
    def stop(self) -> dict[str,Any]:
        with self.lock:
            if self.process is None:return self.snapshot()
            assert self.job is not None
            if self.job['state']!='stopping':
                if self.snapshot().get('job',{}).get('state')=='viewing':
                    try:
                        result=json.loads((self.root/'artifacts/neural-navigation/latest.json').read_text())
                        self.job['closing_completed_view']=bool(result.get('state')=='completed' and result.get('passed') and result.get('updated_at',0)>=self.job['started_at'])
                    except (OSError,ValueError):pass
                self.job['state']='stopping';self._save();process=self.process
                try:os.killpg(process.pid,signal.SIGINT)
                except ProcessLookupError:pass
                threading.Thread(target=self._stop_timeout,args=(process,),daemon=True).start()
            return self.snapshot()
    def _stop_timeout(self,process:subprocess.Popen) -> None:
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            try:os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError:pass
    def close(self) -> None:
        with self.lock:self.closed=True
        self.stop()
        if self.thread:self.thread.join(timeout=15)
        with self.lock:self.closed=True
