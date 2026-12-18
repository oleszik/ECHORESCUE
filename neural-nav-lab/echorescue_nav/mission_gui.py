"""Observer-only viewer attached to the unchanged search/return runner.

The process adapter delays initial control until the cutaway is ready and keeps
an already-paused completed scene for inspection. It never changes plant steps,
goals, policy actions, collision geometry, sensor configuration or executive.
"""
import fcntl,json,os,re,signal,subprocess,threading,time
from pathlib import Path
import xml.etree.ElementTree as ET
from .training import atomic_json


def overlay(run,sequence,inspection=False):
    s=run.get('telemetry') or {};pos=s.get('position');route=s.get('route',[])
    return dict(sequence=sequence,episode=1,phase='inspection' if inspection else 'running',mission_phase=s.get('phase',run.get('mission_phase','outbound')),family=run.get('family',''),wall_time=run.get('updated_at',time.time()),position=pos,goal=s.get('goal'),route=route,waypoint=route[0] if route else None,trail=run.get('path',[])[-900:],lidar_world=s.get('lidar_hits',[]),acoustic_world=s.get('acoustic_hits',[]),sensor_age_s=s.get('sensor_age_s',0),safety_mode=s.get('safety_mode','waiting'),recovery_mode=s.get('recovery_mode','waiting'),beacon_found=s.get('beacon_found',False),success=run.get('state')=='completed',source='Measured returns and mission route',map_points=[],motion_prediction=[])

class DeferredServer:
    def __init__(self,process,session):self.process=process;self.session=session;self.deferred=False
    def __getattr__(self,name):return getattr(self.process,name)
    def terminate(self):
        if self.session.can_inspect():self.deferred=True
        else:self.process.terminate()
    def wait(self,timeout=None):return 0 if self.deferred else self.process.wait(timeout=timeout)
    def kill(self):self.process.kill()

class MissionViewer:
    def __init__(self,output,telemetry):
        self.output=Path(output).absolute();self.telemetry=Path(telemetry).absolute();self.output.mkdir(parents=True,exist_ok=True);self.telemetry.mkdir(parents=True,exist_ok=True);self.started=time.time();self.gui=None;self.servers=[];self.done=threading.Event();self.cancelled=False;self.gui_closed=False;self.interrupted=False;self.in_runner=True;self.inspecting=False;self.sequence=0;self.run_id=None;self.inspection_lock=None;self.original_popen=subprocess.Popen;self.thread=None
        self.state('opening')
    def state(self,state,error=None):
        d=dict(state=state,updated_at=time.time(),started_at=self.started,output=str(self.output),error=error)
        atomic_json(self.output/'view-state.json',d);atomic_json(self.telemetry/'gazebo-view.json',d)
    def latest(self):
        try:
            d=json.loads((self.telemetry/'latest.json').read_text())
            if d.get('updated_at',0)<self.started:return None
            rid=d.get('run_id')
            if self.run_id is not None and rid!=self.run_id:return None
            if rid is not None:self.run_id=rid
            return d
        except (OSError,ValueError):return None
    def can_inspect(self):
        d=self.latest();return bool(self.gui is not None and self.gui.poll() is None and d and d.get('state')=='completed')
    def _signal(self,signum,frame):
        self.cancelled=True
        if self.in_runner and not self.interrupted:
            self.interrupted=True;raise KeyboardInterrupt()
    def configure(self):
        root=Path(__file__).resolve().parents[1];plugin=root/'gui_mission_view/build/libEchoMissionView.so'
        if not plugin.is_file():raise RuntimeError('Build the mission GUI plugin first')
        manifest=json.loads((root/'artifact_manifest.json').read_text()) if (root/'artifact_manifest.json').exists() else None
        if manifest:
            import hashlib
            if hashlib.sha256(plugin.read_bytes()).hexdigest()!=manifest['gui_mission_view/build/libEchoMissionView.so']:raise ValueError('Mission GUI plugin checksum changed')
        env=dict(os.environ);env['QT_QPA_PLATFORM']='xcb';env['GZ_GUI_PLUGIN_PATH']=str(plugin.parent)+os.pathsep+env.get('GZ_GUI_PLUGIN_PATH','');env['ECHORESCUE_CUTAWAY_AUDIT']=str(self.output/'cutaway-audit.json');env['ECHORESCUE_NAV_VIEW']=str(self.output/'flight-view.json');env['ECHORESCUE_NAV_SCREENSHOT']=str(self.output/'live.png');env['ECHORESCUE_MISSION_FINAL_SCREENSHOT']=str(self.output/'completed.png')
        config=Path('/opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/gui/gui.config').read_text();tree=ET.fromstring('<root>'+re.sub(r'<\?xml[^>]*\?>','',config)+'</root>')
        for node in list(tree):
            if node.tag=='plugin' and node.get('filename','') in {'WorldControl','Shapes','Lights','TransformControl','Spawn','EntityContextMenuPlugin','ComponentInspector','EntityTree'}:tree.remove(node)
        config='\n'.join(ET.tostring(x,encoding='unicode') for x in tree)
        config=config.replace('<dialog_on_exit>true</dialog_on_exit>','<dialog_on_exit>false</dialog_on_exit>').replace('show_again="true"','show_again="false"').replace('<width>1000</width>','<width>1100</width>').replace('<height>845</height>','<height>750</height>').replace('<camera_pose>-6 0 6 0 0.5 0</camera_pose>','<camera_pose>10 -3 17 0 1.01 2.13</camera_pose>')
        config+='\n<plugin filename="EchoMissionView" name="EchoMissionView"><gz-gui><property type="string" key="state">floating</property><property type="double" key="width">340</property><property type="double" key="height">700</property><property type="double" key="x">750</property><property type="double" key="y">10</property><property type="bool" key="showTitleBar">true</property></gz-gui></plugin>\n'
        (self.output/'gui.config').write_text(config);return env
    def popen(self,command,*args,**kwargs):
        if not (isinstance(command,(list,tuple)) and command and str(command[0])=='scripts/gazebo.sh' and '-s' in command):return self.original_popen(command,*args,**kwargs)
        server=self.original_popen(command,*args,**kwargs);self.servers.append(server);env=self.configure();world=Path(command[-1]);scene=json.loads(world.with_suffix('.json').read_text());atomic_json(self.output/'flight-view.json',dict(sequence=0,episode=1,phase='initializing',family=scene['family'],position=scene['start'],goal=scene['goal'],route=[],trail=[],lidar_world=[],acoustic_world=[]))
        with (self.output/'gui.log').open('w') as log:self.gui=self.original_popen(['scripts/gazebo.sh','-g','--gui-config',str(self.output/'gui.config'),'-v','2'],stdout=log,stderr=subprocess.STDOUT,env=env)
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            if self.gui.poll() is not None:self.gui_closed=True;raise KeyboardInterrupt('Gazebo window closed before mission startup')
            if server.poll() is not None:raise RuntimeError('Native physics server failed before viewer startup')
            try:
                a=json.loads((self.output/'cutaway-audit.json').read_text())
                if a['hidden_boundaries']==5 and a['still_visible']==0:break
            except (OSError,ValueError,KeyError):pass
            time.sleep(.1)
        else:raise RuntimeError('Mission room cutaway was not ready; mission was not started')
        self.state('running');self.thread=threading.Thread(target=self.observe,daemon=True);self.thread.start();return DeferredServer(server,self)
    def observe(self):
        last=None
        while not self.done.wait(.15):
            d=self.latest()
            if d and (d.get('updated_at')!=last or self.inspecting):
                self.sequence+=1;atomic_json(self.output/'flight-view.json',overlay(d,self.sequence,self.inspecting));last=d.get('updated_at')
            if self.gui is not None and self.gui.poll() is not None:
                self.gui_closed=True
                if self.in_runner and not (d and d.get('state')=='completed') and not self.interrupted:
                    os.kill(os.getpid(),signal.SIGINT)
                return
    def inspection(self):
        self.in_runner=False
        if not self.can_inspect():return
        self.inspection_lock=(self.telemetry/'worker.lock').open('a')
        try:fcntl.flock(self.inspection_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            self.inspection_lock.close();self.inspection_lock=None;return
        self.inspecting=True;self.state('inspection')
        while self.gui.poll() is None and not self.cancelled:
            self.state('inspection');time.sleep(.2)
    def cleanup(self):
        self.done.set()
        if self.thread:self.thread.join(timeout=2)
        if self.gui is not None and self.gui.poll() is None:
            self.gui.terminate()
            try:self.gui.wait(timeout=4)
            except subprocess.TimeoutExpired:self.gui.kill();self.gui.wait()
        for server in self.servers:
            if server.poll() is None:
                server.terminate()
                try:server.wait(timeout=5)
                except subprocess.TimeoutExpired:server.kill();server.wait()
        if self.inspection_lock:self.inspection_lock.close();self.inspection_lock=None
        self.state('closed')
