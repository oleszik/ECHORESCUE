"""Publish privileged STATIC geometry as an explicitly declared map prior.

This changes the information available to the robot and defines a separate
known-map experiment. Mover identities/paths and evaluator witnesses are excluded.
"""
import argparse,hashlib,json
from pathlib import Path
from echorescue_nav.room_traffic_world import layout
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--seeds',type=int,nargs='+',required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(exist_ok=True,parents=True)
    if (a.output/'manifest.json').exists():raise ValueError('Use an empty map publication directory')
    entries={}
    for seed in a.seeds:
        scene=layout(seed);name=f'static-{seed}.json';path=a.output/name
        data=dict(version=1,map_id=f'echorescue-survey-{seed}',frame='world',bounds=[10.,10.,4.],immutable_during_mission=True,static_boxes=scene['boxes'],provenance='Surveyed static simulator geometry; extra declared prior, not available in the sensor-only benchmark')
        path.write_text(json.dumps(data,indent=2,sort_keys=True)+'\n');entries[str(seed)]=dict(file=name,map_id=data['map_id'],sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    manifest=a.output/'manifest.json';manifest.write_text(json.dumps(dict(scope=__doc__,maps=entries),indent=2,sort_keys=True)+'\n');print(json.dumps(dict(manifest=str(manifest),sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),maps=len(entries))))
