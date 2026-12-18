"""Watch the trained, sensor-planned v6 policy navigate connected layouts."""
import argparse,json,os,subprocess,time,signal
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from echorescue_nav.mission_native import generate_mission_world,MissionNearNative,MissionDynamicNative
from echorescue_nav.conflict_scenes import FAMILIES
from echorescue_nav.gazebo import add
from echorescue_nav.geometry import swept_collision
from echorescue_nav.outage_safety import RecoveryAgent as PlannedAgent
from echorescue_nav.robust_sensing import valid_frame
from echorescue_nav.evasive_audit import audit as audit_trace
from echorescue_nav.evasive_env import EvasiveNativeEnv as PhysicalPredictiveEnv
from echorescue_nav.mission_model import load_mission as load_planned
from echorescue_nav.training import atomic_json

from echorescue_nav.outage_view import OutageFlightView as FlightView


def release_env(env):
    env.close()
    topics=['/neural/odometry','/neural/lidar','/neural/imu','/neural/contacts','/world/neural_lab/model/drone/link/base_link/sensor/contact/contact']
    topics += [f'/dynamic/mover_{i}/odometry' for i in range(len(env.movers))]
    for topic in topics:env.node.unsubscribe(topic)

def sensor_frame(env):
    return env.rotation,np.zeros(3),env.sensor_age

def main():
    p=argparse.ArgumentParser();p.add_argument('--profile',choices=['near','v6'],default='near');p.add_argument('--family');p.add_argument('--seed',type=int,default=23040000000);a=p.parse_args();a.family=a.family or ('crossing_loss' if a.profile=='near' else 'doorway')
    if a.profile=='v6' and a.family not in ['doorway','double_crossing']:raise ValueError('Native release v6 scope is doorway/double_crossing')
    root=Path('results/simulation_release_live');root.mkdir(parents=True,exist_ok=True)
    plugin=Path('gui_cutaway/build/libEchoRescueCutaway.so').resolve()
    if not plugin.exists():raise RuntimeError('Build gui_cutaway first')
    os.environ['GZ_GUI_PLUGIN_PATH']=str(plugin.parent)+os.pathsep+os.environ.get('GZ_GUI_PLUGIN_PATH','')
    audit=(root/'cutaway_audit.json').resolve();audit.unlink(missing_ok=True);os.environ['ECHORESCUE_CUTAWAY_AUDIT']=str(audit)
    (root/'manager.pid').write_text(str(os.getpid()))
    nav_file=(root/'flight_view.json').resolve();nav_file.unlink(missing_ok=True)
    os.environ['ECHORESCUE_NAV_VIEW']=str(nav_file)
    os.environ['ECHORESCUE_NAV_SCREENSHOT']=str((root/'perception-view.png').resolve())
    world=root/'world.sdf';scene=generate_mission_world(world,a.profile,a.family,a.seed)
    tree=ET.parse(world);w=tree.getroot().find('world')
    for visual in w.findall("model[@name='drone']//visual"):
        material=visual.find('material')
        for field in ('ambient','diffuse'):
            item=material.find(field)
            if item is None:item=ET.SubElement(material,field)
            item.text='1 .23 .025 1'
    ET.indent(tree);tree.write(world,encoding='unicode')
    config=Path('/opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/gui/gui.config').read_text()
    config=config.replace('show_again="true"','show_again="false"').replace('<width>1000</width>','<width>1500</width>').replace('<height>845</height>','<height>950</height>')
    config=config.replace('<camera_pose>-6 0 6 0 0.5 0</camera_pose>','<camera_pose>10 -3 17 0 1.01 2.13</camera_pose>')
    config+='\n<plugin filename="EchoRescueCutaway" name="EchoRescueCutaway"><gz-gui><property type="string" key="state">floating</property><property type="double" key="width">420</property><property type="double" key="height">830</property><property type="double" key="x">1060</property><property type="double" key="y">10</property><property type="bool" key="showTitleBar">true</property></gz-gui></plugin>\n'
    (root/'gui.config').write_text(config)
    model,card=load_planned();server=None;gui=None;env=None;episode=0
    def start_server():
        with (root/'server.log').open('a') as log:return subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        server=start_server();time.sleep(2)
        with (root/'gui.log').open('w') as log:gui=subprocess.Popen(['scripts/gazebo.sh','-g','--gui-config',str(root/'gui.config'),'-v','2'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        time.sleep(3)
        while gui.poll() is None and server.poll() is None:
            episode+=1;env=(MissionNearNative if a.profile=='near' else MissionDynamicNative)(world.with_suffix('.json'),backup=True);env.max_steps=1200
            obs,_=env.reset(seed=a.seed);agent=PlannedAgent(model);view=FlightView(agent,nav_file);deadline=time.monotonic()+10
            while time.monotonic()<deadline:
                try:
                    record=json.loads(audit.read_text())
                    if record['hidden_boundaries']==5 and record['still_visible']==0:break
                except (FileNotFoundError,json.JSONDecodeError):pass
                time.sleep(.1)
            else:raise RuntimeError('Persistent room cutaway unavailable')
            atomic_json(root/f'cutaway_episode_{episode}.json',record)
            rotation,offset,age=sensor_frame(env)
            path=[env.pos.copy()];trace=[]
            view.publish(env,rotation,offset,path,episode,a.family+" · "+env.shield.backup_mode.upper()+(" · SURVEY HOLD" if env.dynamic_time<env.scene["survey_hold_s"] else " · NAVIGATING"),dict(sensor_age_s=age,mission_phase="survey_hold" if env.dynamic_time<env.scene["survey_hold_s"] else "navigate"))
            for tick in range(env.max_steps):
                t=time.monotonic();rotation,offset,age=sensor_frame(env)
                echo_age=env.echo_age;echo_stamp=env.echo_frame.stamp;echo_valid=valid_frame(env.echo_frame);control_stamp=env.frame.stamp;control_valid=valid_frame(env.frame)
                action=agent.act(obs,env.estimated_pos,env.control_goal,env.frame,age)
                if tick%2==0:view.publish(env,rotation,offset,path,episode,a.family+" · "+env.shield.backup_mode.upper()+(" · SURVEY HOLD" if env.dynamic_time<env.scene["survey_hold_s"] else " · NAVIGATING"),dict(sensor_age_s=age,mission_phase="survey_hold" if env.dynamic_time<env.scene["survey_hold_s"] else "navigate"))
                obs,_,term,trunc,info=env.step(action);path.append(env.pos.copy())
                trace.append(dict(control_sensor_age=age,control_frame_stamp=control_stamp,control_frame_valid=bool(control_valid),safe_command=env.shield.last_command.tolist(),mode=getattr(env.shield,'emergency_mode','normal') if getattr(env.shield,'emergency_mode','normal')!='normal' else info['backup_mode'],echo_age=echo_age,echo_stamp=echo_stamp,echo_valid=bool(echo_valid)))
                atomic_json(root/'status.json',dict(episode=episode,family=a.family,model=card['name'],position=env.pos.tolist(),replans=agent.planner.replans,map_updates=agent.planner.map_updates,**info))
                time.sleep(max(0,.1-(time.monotonic()-t)))
                if term or trunc or gui.poll() is not None:
                    rotation,offset,age=sensor_frame(env)
                    view.publish(env,rotation,offset,path,episode,a.family+" · "+env.shield.backup_mode.upper()+(" · SURVEY HOLD" if env.dynamic_time<env.scene["survey_hold_s"] else " · NAVIGATING"),dict(info,sensor_age_s=age))
                    break
            result=dict(recovery_trace_audit=audit_trace(trace,True),control_trace=trace,episode=episode,family=a.family,path=[x.tolist() for x in path],replans=agent.planner.replans,**info)
            atomic_json(root/f'episode_{episode}.json',result);print(json.dumps({k:v for k,v in result.items() if k!='path'}),flush=True)
            time.sleep(4);view.restarting();release_env(env);env=None;os.killpg(server.pid,signal.SIGTERM)
            try:server.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(server.pid,signal.SIGKILL);server.wait()
            if gui.poll() is not None:break
            server=start_server();time.sleep(2)
    finally:
        if env is not None:release_env(env)
        for process in (gui,server):
            if process is not None and process.poll() is None:
                os.killpg(process.pid,signal.SIGTERM)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()


if __name__=='__main__':main()
