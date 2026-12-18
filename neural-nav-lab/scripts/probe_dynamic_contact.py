"""Intentional simulation-only collision to verify native contact notifications."""
import json,time,subprocess
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from echorescue_nav.dynamic_native import generate_dynamic_world,DynamicNativeEnv
from echorescue_nav.training import atomic_json

def main():
 root=Path('runs/dynamic_v6/contact_probe');root.mkdir(parents=True,exist_ok=True);world=root/'contact.sdf'
 data=generate_dynamic_world(world,'crossing',123);data.update(start=[5,5,2],goal=[8.8,5,2],yaw=0.)
 data['movers'][0].update(centre=[6,5,2],amplitude=[0,0,0],phase=0.)
 world.with_suffix('.json').write_text(json.dumps(data));tree=ET.parse(world)
 tree.getroot().find("world/model[@name='drone']/pose").text='5 5 2 0 0 0';tree.getroot().find("world/model[@name='mover_0']/pose").text='6 5 2 0 0 0';tree.write(world,encoding='unicode')
 with world.with_suffix('.log').open('w') as log:server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
 env=None
 try:
  time.sleep(2);env=DynamicNativeEnv(world.with_suffix('.json'));env.reset(seed=123);env.dynamic_active=False
  msg=env.Twist();msg.linear.x=.8;env.publisher.publish(msg)
  for i in range(40):
   env._advance();env._sync()
   if env.contacts:break
  env.publisher.publish(env.Twist());result=dict(expected_intentional_collision=True,native_contact_received=bool(env.contacts),steps=i+1,position=env.pos.tolist());atomic_json(root/'results.json',result);print(result,flush=True)
  assert env.contacts,'No native contact notification from /neural/contacts'
 finally:
  if env:env.close()
  server.terminate()
  try:server.wait(timeout=8)
  except subprocess.TimeoutExpired:server.kill();server.wait()
if __name__=='__main__':main()
