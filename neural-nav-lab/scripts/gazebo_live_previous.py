"""Visible, real-time paced native Gazebo demo of the selected navigation stack."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from echorescue_nav.gazebo import generate
from echorescue_nav.physical_search import PhysicalPredictiveEnv
from echorescue_nav.selected import load_selected
from echorescue_nav.training import atomic_json


def setup(root):
    world=root/'demo.sdf'
    generate(world,32003,2)
    tree=ET.parse(world);w=tree.getroot().find('world')
    for i in range(14):
        visual=w.find(f"model[@name='obstacle_{i}']/link/visual")
        if visual is not None:
            material=visual.find('material')
            for name in ('ambient','diffuse'):
                item=material.find(name)
                if item is None:item=ET.SubElement(material,name)
                item.text='.32 .38 .46 1' if i<6 else '.55 .65 .78 1'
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
    config=config.replace('<camera_pose>-6 0 6 0 0.5 0</camera_pose>','<camera_pose>8.7 1.0 3.75 0 0.16 2.46</camera_pose>')
    (root/'gui.config').write_text(config)
    return world


def main():
    root=Path('results/live_demo');root.mkdir(parents=True,exist_ok=True)
    world=setup(root)
    model,card=load_selected()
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
            for _ in range(env.max_steps):
                start=time.monotonic()
                action,_=model.predict(obs,deterministic=True)
                obs,_,term,trunc,info=env.step(action)
                atomic_json(root/'status.json',dict(episode=episode,position=env.pos.tolist(),model=card['name'],**info))
                time.sleep(max(0,.1-(time.monotonic()-start)))
                if term or trunc or gui.poll() is not None:break
            print(json.dumps(dict(episode=episode,**info)),flush=True)
            time.sleep(4)
    finally:
        if env is not None:env.close()
        for process in (gui,server):
            if process is not None and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:process.kill();process.wait()


if __name__=='__main__':main()
