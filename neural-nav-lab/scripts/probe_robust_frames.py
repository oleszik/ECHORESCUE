"""Actual native command/odometry frame check at four headings."""
import json,subprocess,time
from pathlib import Path
import numpy as np
from echorescue_nav.gazebo import generate
from echorescue_nav.robust_native import RobustNativeEnv
from echorescue_nav.training import atomic_json

def main():
 root=Path('runs/robustness_v5/frame_probe');root.mkdir(parents=True,exist_ok=True);rows=[]
 for i,yaw in enumerate([0.,np.pi/2,-np.pi/2,np.pi]):
  world=root/f'heading_{i}.sdf';generate(world,100+i,0)
  meta=json.loads(world.with_suffix('.json').read_text());meta.update(start=[5,5,2],goal=[8,8,2],yaw=yaw);world.with_suffix('.json').write_text(json.dumps(meta))
  with world.with_suffix('.log').open('w') as log:server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
  env=None
  try:
   time.sleep(2);env=RobustNativeEnv(world.with_suffix('.json'),stage=1);env.reset(seed=100+i);start=env.pos.copy()
   for _ in range(20):env.step([.8,0,0])
   delta=env.pos-start;row=dict(yaw=yaw,delta=delta.tolist(),velocity=env.velocity.tolist(),pose_yaw=float(np.arctan2(env.rotation[1,0],env.rotation[0,0])),passed=bool(delta[0]>.5 and abs(delta[1])<.12 and abs(delta[2])<.15));rows.append(row);print(row,flush=True)
  finally:
   if env:env.close()
   server.terminate()
   try:server.wait(timeout=8)
   except subprocess.TimeoutExpired:server.kill();server.wait()
  atomic_json(root/'results.json',rows)
 assert all(x['passed'] for x in rows),'Coordinate frame probe failed'
if __name__=='__main__':main()
