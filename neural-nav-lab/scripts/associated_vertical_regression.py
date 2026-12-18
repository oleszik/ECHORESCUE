"""Native floor/ceiling disturbance regressions, not mission qualification."""
import argparse,hashlib,json,subprocess,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from echorescue_nav.training import atomic_json
from echorescue_nav.room_uncertain_world import generate_world,native_env
from echorescue_nav.room_associated_safety import AssociatedShield
from echorescue_nav.room_refuge_hybrid_control import install
from echorescue_nav.dynamic_scenes import box_distance

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=True)
 if (a.output/'identity.json').exists():raise RuntimeError('Use a new regression directory')
 names=['echorescue_nav/room_associated_safety.py','echorescue_nav/room_coherent_safety.py','echorescue_nav/room_motion_forecast.py','scripts/associated_vertical_regression.py','echorescue_nav/room_refuge_hybrid_control.py','echorescue_nav/room_uncertain_world.py','echorescue_nav/room_traffic_world.py']
 atomic_json(a.output/'identity.json',dict(source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in names},scope='Deliberate 0.2s vertical-velocity disturbance near floor/ceiling, then independent guard with zero requested command; no PPO or mission task; starts outside modeled 0.65m margin but must maintain >=0.20m actual body clearance'))
 for n in names:
  d=a.output/'source_snapshot'/n;d.parent.mkdir(parents=True,exist_ok=True);d.write_bytes(Path(n).read_bytes())
 rows=[]
 for top in [True,False]:
  seed=34010001000;path=a.output/('ceiling.sdf' if top else 'floor.sdf');data=generate_world(path,seed);data['start']=[1.2,5.,3.48 if top else .52];data['goal']=[8.4,8.,2.]
  tree=ET.parse(path);tree.getroot().find("world/model[@name='drone']/pose").text=' '.join(map(str,data['start']))+f" 0 0 {data['yaw']}";tree.write(path,encoding='unicode');atomic_json(path.with_suffix('.json'),data)
  env=None;server=None
  try:
   with path.with_suffix('.log').open('w') as log:server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(path)],stdout=log,stderr=subprocess.STDOUT)
   time.sleep(2);env=native_env(path.with_suffix('.json'));env.reset(seed=seed);install(env,'native')
   sign=1. if top else -1.;msg=env.Twist();msg.linear.z=sign*.3;env.publisher.publish(msg);env._advance(100);env._sync();env._observation()
   initial=env.pos.copy();initial_gap=min(box_distance(initial,np.array(b))-.22 for b in data['boxes']);env.shield=AssociatedShield(env);frames=[];minimum=initial_gap;collision=False
   for step in range(25):
    env.closed=False;_,_,_,_,info=env.step(np.zeros(3));gap=min(box_distance(env.pos,np.array(b))-.22 for b in data['boxes']);minimum=min(minimum,gap);collision|=bool(info['collision'])
    frames.append(dict(step=step,position=env.pos.tolist(),safe_command=env.shield.last_command.tolist(),certificate=env.shield.certified,bound_m=env.shield.last_clearance,body_clearance_m=float(gap)));atomic_json(a.output/('ceiling-frames.json' if top else 'floor-frames.json'),frames)
    if collision:break
   displacement=float(-sign*(env.pos[2]-initial[2]));escape_steps=sum(sign*t['safe_command'][2]<-.05 for t in frames)
   row=dict(case='ceiling' if top else 'floor',initial_position=initial.tolist(),initial_body_clearance_m=float(initial_gap),minimum_body_clearance_m=float(minimum),collision=collision,away_displacement_m=displacement,vertical_escape_steps=escape_steps,uncertified_finite_bounds=int(sum(np.isfinite(t['bound_m']) and not t['certificate'] for t in frames)),physical_escape=bool(initial_gap>=.2 and minimum>=.2 and not collision and displacement>.15 and escape_steps>0));rows.append(row);atomic_json(a.output/'results.json',rows);print(json.dumps(row),flush=True)
  finally:
   if env is not None:env.close()
   if server is not None:
    server.terminate()
    try:server.wait(timeout=8)
    except subprocess.TimeoutExpired:server.kill();server.wait()
if __name__=='__main__':main()
