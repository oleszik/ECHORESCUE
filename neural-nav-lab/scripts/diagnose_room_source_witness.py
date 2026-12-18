"""Optimistic endpoint bound from one source-compatible body explanation.
No runtime commands, no assertion of a complete scene or executed actor path.
"""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import raycast
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_source_consistency import _witness
from scripts.diagnose_room_map_reachability import endpoint_box
from scripts.analyze_room_source_consistency import owned_indices


def box_signed(points,centre,half):
    delta=np.abs(points-centre)-half
    return np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)


def main():
    p=argparse.ArgumentParser();p.add_argument('--capture',type=Path,required=True);p.add_argument('--source-analysis',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--pitch',type=float,default=.04);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    if not .01<=a.pitch<=.1:raise ValueError('Pitch outside diagnostic limits')
    row=json.loads(a.capture.read_text())[0];source=json.loads(a.source_analysis.read_text())
    if source['input_sha256']!=hashlib.sha256(a.capture.read_bytes()).hexdigest():raise ValueError('Capture/source mismatch')
    prior=load_manifest(a.maps,a.maps_sha256,row['seed']);d=row['visibility_records'][-1];data=d['inputs'];bias=np.array(d['map_validation']['bias']);now=data['frame']['stamp']+data['age']
    lo,hi=endpoint_box(np.array(data['position']),np.array(data['velocity']),d['cap'],data['acceleration']);lo=np.maximum(lo-bias-.06,0.);hi=np.minimum(hi-bias+.06,[10.,10.,4.])
    axes=[np.linspace(x,y,int(np.ceil((y-x)/a.pitch))+1) for x,y in zip(lo,hi)];spacing=np.array([max(np.diff(x),default=0.) for x in axes]);cover=float(np.linalg.norm(spacing)/2);grid=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1).reshape(-1,3)
    best=None;tested=0
    for item in source['analyses'][0]['sources']:
        q=next((q for q in d['hypotheses'] if q['stamp']==item['source_stamp'] and q['centre']==item['centre']),None)
        if q is None:continue
        proof=q['source_proof'];raw=next(x['inputs']['frame'] for x in row['visibility_records'] if x['inputs']['frame']['stamp']==q['stamp']);indices=owned_indices(proof,raw)
        origin=np.array(proof['source_origin']);rays=np.array(raw['rays']);ranges=np.array(raw['ranges']);model=next(m for m in item['models'] if m['template']=='thin_obstacle');fit=model['fit'];half=np.array(fit['half_dimensions_m']);pose=np.array(fit['map_free_compatibility_pose']);static=raycast(origin+pose,rays,prior.boxes);valid=np.flatnonzero(np.isfinite(ranges)&(ranges>.1)&(ranges<9.9));e=fit['range_bound_m']
        for index in indices:
            for offset in [-.08,-.04,0.,.04,.08]:
                point=origin+pose+rays[index]*(ranges[index]+offset)
                for axis in range(3):
                    centre=point.copy();centre[axis]+=np.sign(rays[index,axis])*half[axis]
                    witness=_witness(centre,half,prior.boxes,origin,rays,ranges,indices,valid,pose,static,e)
                    if witness is None:continue
                    tested+=1;distance=box_signed(grid,centre,half);normal=distance-.8*(now-q['stamp']+2.4);loss=normal-.08;upper=float(normal.max()+cover)
                    if best is None or upper<best['normal_optimistic_upper_m']:
                        i=int(np.argmax(normal));best=dict(source_stamp=q['stamp'],source_witness=witness,body_half_m=half.tolist(),generating_ray=int(index),range_offset_m=offset,normal_best_grid_m=float(normal[i]),normal_optimistic_upper_m=upper,loss_optimistic_upper_m=float(loss.max()+cover),best_endpoint=grid[i].tolist(),normal_new_refuge_impossible=bool(upper<1.))
    out=dict(scope='Offline bound under a selected partial source explanation. One rigid thin body, exact Euclidean 3D speed ball at .8m/s; all other hazards, raw collisions and world clearance ignored. Endpoint control sphere relaxed to componentwise caps; required braking retained; current pose uncertainty enlarges endpoint box. No proof of a complete alternative scene or collision-free actor path.',capture_sha256=hashlib.sha256(a.capture.read_bytes()).hexdigest(),source_sha256=hashlib.sha256(a.source_analysis.read_bytes()).hexdigest(),seed=row['seed'],now=now,endpoint_box=[lo.tolist(),hi.tolist()],grid_points=len(grid),lipschitz_cover_m=cover,source_compatible_witnesses_tested=tested,best_counterexample=best,new_refuge_threshold_m=1.,runtime_integration=False)
    a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out))
if __name__=='__main__':main()
