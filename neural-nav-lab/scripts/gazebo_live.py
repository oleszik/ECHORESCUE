"""Visible, real-time paced native Gazebo demo of the selected navigation stack."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np
import xml.etree.ElementTree as ET
from echorescue_nav.gazebo import generate, solid, add
from echorescue_nav.geometry import room_boxes, swept_collision
from echorescue_nav.physical_search import PhysicalPredictiveEnv
from echorescue_nav.selected import load_selected
from echorescue_nav.training import atomic_json


def setup(root):
    world=root/'demo.sdf'
    generate(world,32003,0)
    tree=ET.parse(world);w=tree.getroot().find('world')
    start=np.array([1.2,5.,1.8]);target=np.array([8.5,5.,1.8])
    blocks=np.array([[[3.6,4.2,1.0],[4.4,5.8,2.6]],[[5.6,4.2,1.0],[6.4,5.8,2.6]]])
    scene=json.loads(world.with_suffix('.json').read_text())
    scene.update(start=start.tolist(),goal=target.tolist(),boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),blocks)).tolist(),difficulty=2)
    scene['direct_path_blockers']=sum(swept_collision(start,target,box[None]) for box in blocks)
    assert scene['direct_path_blockers']==2
    world.with_suffix('.json').write_text(json.dumps(scene,indent=2))
    w.find("model[@name='drone']/pose").text=' '.join(map(str,start))+' 0 0 0'
    for index,(lo,hi) in enumerate(blocks,6):
        model=ET.SubElement(w,'model',name=f'obstacle_{index}')
        add(model,'static','true');add(model,'pose',' '.join(map(str,(lo+hi)/2))+' 0 0 0')
        solid(ET.SubElement(model,'link',name='body'),'box',' '.join(map(str,hi-lo)))
    # Reference marks are visual only, excluded from the LiDAR mask.
    for index,x in enumerate(np.arange(start[0],target[0],.3)):
        mark=ET.SubElement(w,'model',name=f'DIRECT_PATH_{index}')
        add(mark,'static','true');add(mark,'pose',f'{x} 5 1.8 0 0 0')
        vis=ET.SubElement(ET.SubElement(mark,'link',name='mark'),'visual',name='mark')
        add(vis,'visibility_flags',2)
        geom=ET.SubElement(ET.SubElement(vis,'geometry'),'box');add(geom,'size','.12 .025 .025')
        mat=ET.SubElement(vis,'material');add(mat,'ambient','0 .9 1 1');add(mat,'diffuse','0 .9 1 1')
    for i in range(14):
        visual=w.find(f"model[@name='obstacle_{i}']/link/visual")
        if visual is not None:
            material=visual.find('material')
            for name in ('ambient','diffuse'):
                item=material.find(name)
                if item is None:item=ET.SubElement(material,name)
                item.text='.32 .38 .46 1' if i<6 else '.85 .12 .08 1'
    for visual in w.findall("model[@name='drone']//visual"):
        material=visual.find('material')
        for name in ('ambient','diffuse'):
            item=material.find(name)
            if item is None:item=ET.SubElement(material,name)
            item.text='1 .23 .025 1'
    scene=json.loads(world.with_suffix('.json').read_text())
    goal=ET.SubElement(w,'model',name='GREEN_GOAL')
    ET.SubElement(goal,'static').text='true'
    ET.SubElement(goal,'pose').text=' '.join(map(str,scene['goal']))+' 0 0 0'
    link=ET.SubElement(goal,'link',name='goal')
    visual=ET.SubElement(link,'visual',name='goal_marker')
    ET.SubElement(visual,'visibility_flags').text='2'  # excluded from LiDAR mask1
    ET.SubElement(visual,'transparency').text='.45'
    geom=ET.SubElement(visual,'geometry');ET.SubElement(ET.SubElement(geom,'sphere'),'radius').text='.35'
    material=ET.SubElement(visual,'material')
    ET.SubElement(material,'ambient').text='0 1 .2 1';ET.SubElement(material,'diffuse').text='0 1 .2 1'
    ET.indent(tree);tree.write(world,encoding='unicode')
    config=Path('/opt/ros/lyrical/opt/gz_sim_vendor/share/gz/gz-sim/gui/gui.config').read_text()
    config=config.replace('show_again="true"','show_again="false"').replace('<width>1000</width>','<width>1500</width>').replace('<height>845</height>','<height>950</height>')
    config=config.replace('<camera_pose>-6 0 6 0 0.5 0</camera_pose>','<camera_pose>10 -3 7 0 0.50 2.13</camera_pose>')
    plugin_path=Path('gui_cutaway/build/libEchoRescueCutaway.so').resolve()
    config+=f'\n<plugin filename="EchoRescueCutaway" name="EchoRescueCutaway"><gz-gui><property type="string" key="state">floating</property><property type="double" key="width">1</property><property type="double" key="height">1</property><property type="bool" key="showTitleBar">false</property></gz-gui></plugin>\n'
    (root/'gui.config').write_text(config)
    return world


def main():
    root=Path('results/obstructed_demo');root.mkdir(parents=True,exist_ok=True)
    plugin_path=Path('gui_cutaway/build/libEchoRescueCutaway.so').resolve()
    if not plugin_path.exists():
        raise RuntimeError('Build gui_cutaway with CMake before starting the viewer')
    os.environ['GZ_GUI_PLUGIN_PATH']=str(plugin_path.parent)+os.pathsep+os.environ.get('GZ_GUI_PLUGIN_PATH','')
    world=setup(root)
    model,card=load_selected()
    (root/'manager.pid').write_text(str(os.getpid()))
    audit_path=(root/'cutaway_audit.json').resolve()
    audit_path.unlink(missing_ok=True)
    os.environ['ECHORESCUE_CUTAWAY_AUDIT']=str(audit_path)
    with (root/'server.log').open('w') as log:
        server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
    gui=None;env=None
    try:
        time.sleep(2)
        with (root/'gui.log').open('w') as log:
            gui=subprocess.Popen(['scripts/gazebo.sh','-g','--gui-config',str(root/'gui.config'),'-v','2'],stdout=log,stderr=subprocess.STDOUT)
        time.sleep(3)
        if gui.poll() is not None:raise RuntimeError('Gazebo GUI exited; inspect gui.log')
        env=PhysicalPredictiveEnv(world.with_suffix('.json'))
        episode=0
        while gui.poll() is None and server.poll() is None:
            episode+=1
            obs,_=env.reset(seed=32003)
            deadline=time.monotonic()+10
            while time.monotonic()<deadline:
                try:
                    audit=json.loads(audit_path.read_text())
                    if audit['hidden_boundaries']==5 and audit['still_visible']==0:break
                except (FileNotFoundError,json.JSONDecodeError):pass
                time.sleep(.1)
            else:raise RuntimeError('Persistent cutaway did not hide all enclosing surfaces')
            atomic_json(root/f'cutaway_episode_{episode}.json',audit)
            if episode==1:time.sleep(5)
            path=[env.pos.copy()]
            for _ in range(env.max_steps):
                start=time.monotonic()
                action,_=model.predict(obs,deterministic=True)
                obs,_,term,trunc,info=env.step(action)
                path.append(env.pos.copy())
                detour=max(float(np.linalg.norm(p[1:]-[5,1.8])) for p in path)
                atomic_json(root/'status.json',dict(episode=episode,direct_path_blockers=2,max_detour_m=detour,position=env.pos.tolist(),model=card['name'],**info))
                time.sleep(max(0,.1-(time.monotonic()-start)))
                if term or trunc or gui.poll() is not None:break
            atomic_json(root/f'episode_{episode}.json',dict(episode=episode,direct_path_blockers=2,max_detour_m=detour,path=[p.tolist() for p in path],**info))
            print(json.dumps(dict(episode=episode,direct_path_blockers=2,max_detour_m=detour,**info)),flush=True)
            time.sleep(4)
            # Native reset leaves motor/controller state behind. Use a fresh
            # server for each physical trial, as in the qualification campaign.
            env.close();env=None
            server.terminate()
            try:server.wait(timeout=8)
            except subprocess.TimeoutExpired:server.kill();server.wait()
            if gui.poll() is not None:break
            with (root/'server.log').open('a') as log:
                server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
            time.sleep(2)
            env=PhysicalPredictiveEnv(world.with_suffix('.json'))
    finally:
        if env is not None:env.close()
        for process in (gui,server):
            if process is not None and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:process.kill();process.wait()


if __name__=='__main__':main()
