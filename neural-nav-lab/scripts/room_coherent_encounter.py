"""Controlled native approach to a stationary request; diagnostic, not mission qualification."""
import argparse,hashlib,json,subprocess,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from echorescue_nav.training import atomic_json
from echorescue_nav.room_uncertain_world import generate_world,native_env
from echorescue_nav.room_coherent_safety import RoomCoherentShield
from echorescue_nav.room_refuge_hybrid_control import install
from echorescue_nav.dynamic_scenes import Mover,box_distance

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=True)
 names=['echorescue_nav/room_surface_tracking.py','echorescue_nav/room_coherent_safety.py','echorescue_nav/room_motion_forecast.py','echorescue_nav/room_surface_safety.py','scripts/room_coherent_encounter.py','echorescue_nav/room_refuge_hybrid_control.py','echorescue_nav/room_uncertain_world.py','echorescue_nav/room_traffic_world.py']
 identity=dict(source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in names},seeds=[34010001000,34010001001],steps=160,scope='Actual Gazebo approach exposure with zero requested velocity; no PPO or mission task; modified starting pose and occupant phase; truth only in scene setup/evaluation')
 if (a.output/'identity.json').exists():raise RuntimeError('Use a new diagnostic directory; recorded outcomes are retained')
 atomic_json(a.output/'identity.json',identity)
 for n in names:
  d=a.output/'source_snapshot'/n;d.parent.mkdir(parents=True,exist_ok=True);d.write_bytes(Path(n).read_bytes())
 rows=[]
 for seed in identity['seeds']:
  path=a.output/f'encounter_{seed}.sdf';data=generate_world(path,seed);start=np.array([5.8,2.5,2.]);data['start']=start.tolist();data['goal']=[4.5,8.,2.];data['movers'][0]['phase']=float(np.pi)
  tree=ET.parse(path);w=tree.getroot().find('world');w.find("model[@name='drone']/pose").text=' '.join(map(str,start))+f" 0 0 {data['yaw']}"
  m=Mover.from_dict(data['movers'][0]);w.find("model[@name='mover_0']/pose").text=' '.join(map(str,m.position(0)))+' 0 0 0';tree.write(path,encoding='unicode');atomic_json(path.with_suffix('.json'),data)
  assert min(box_distance(start,np.array(b)) for b in data['boxes'])>.8
  server=None;env=None
  try:
   with path.with_suffix('.log').open('w') as log:server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(path)],stdout=log,stderr=subprocess.STDOUT)
   time.sleep(2);env=native_env(path.with_suffix('.json'));env.reset(seed=seed);install(env,'native');env.shield=RoomCoherentShield(env);frames=[];minimum=np.inf;counterfactual=np.inf;collision=False
   for step in range(identity['steps']):
    env.closed=False;_,_,_,_,info=env.step(np.zeros(3));minimum=min(minimum,min(box_distance(env.pos,np.array(b))-.22 for b in data['boxes']),info['min_dynamic_clearance'])
    counterfactual=min(counterfactual,min(box_distance(start,np.array([p-m.half,p+m.half]))-.22 for p,m in zip(env.mover_positions,env.movers)))
    frames.append(dict(step=step,position=env.pos.tolist(),sensor_age=env.sensor_age,safe_command=env.shield.last_command.tolist(),predicted_clearance=env.shield.last_clearance,certificate=env.shield.certified,confirmed_tracks=env.shield.confirmed_count,uncertain_tracks=env.shield.uncertain_count,mover_positions=[p.tolist() for p in env.mover_positions]))
    atomic_json(a.output/f'frames_{seed}.json',frames)
    collision|=bool(info['collision'])
    if collision:break
   row=dict(seed=seed,collision=collision,minimum_body_clearance_m=float(minimum),stationary_counterfactual_clearance_m=float(counterfactual),encounter_steps=env.encounter_steps,max_actor_path_error_m=env.max_motion_error,steps=len(frames),escape_steps=int(sum(np.linalg.norm(t['safe_command'])>.05 for t in frames)),uncertified_finite_bounds=int(sum(np.isfinite(t['predicted_clearance']) and not t['certificate'] for t in frames)),physical_avoidance=bool(not collision and minimum>=.2 and counterfactual<0 and env.encounter_steps>=10 and env.max_motion_error<=.15),frames=frames)
   rows.append(row);atomic_json(a.output/'results.json',rows);print(json.dumps({k:v for k,v in row.items() if k!='frames'}),flush=True)
  finally:
   if env is not None:env.close()
   if server is not None:
    server.terminate()
    try:server.wait(timeout=8)
    except subprocess.TimeoutExpired:server.kill();server.wait()
if __name__=='__main__':main()
