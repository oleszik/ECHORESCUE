"""Recheck a source witness, optimistic endpoint bound and static sweep."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import raycast
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_source_consistency import _witness
from scripts.analyze_room_source_consistency import owned_indices
from scripts.diagnose_room_map_reachability import endpoint_box


def main():
    p=argparse.ArgumentParser();p.add_argument('--capture',type=Path,required=True);p.add_argument('--bound',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--pitch',type=float,default=.04);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    bound=json.loads(a.bound.read_text());row=json.loads(a.capture.read_text())[0]
    if bound['capture_sha256']!=hashlib.sha256(a.capture.read_bytes()).hexdigest():raise ValueError('Different capture')
    best=bound['best_counterexample'];w=best['source_witness'];half=np.array(best['body_half_m']);centre=np.array(w['centre']);pose=np.array(w['origin_translation']);prior=load_manifest(a.maps,a.maps_sha256,row['seed']);d=row['visibility_records'][-1]
    q=next(q for q in d['hypotheses'] if q['stamp']==best['source_stamp']);proof=q['source_proof'];raw=next(x['inputs']['frame'] for x in row['visibility_records'] if x['inputs']['frame']['stamp']==q['stamp']);indices=owned_indices(proof,raw);origin=np.array(proof['source_origin']);rays=np.array(raw['rays']);ranges=np.array(raw['ranges']);valid=np.flatnonzero(np.isfinite(ranges)&(ranges>.1)&(ranges<9.9));static=raycast(origin+pose,rays,prior.boxes)
    witness=_witness(centre,half,prior.boxes,origin,rays,ranges,indices,valid,pose,static,.10)
    data=d['inputs'];bias=np.array(d['map_validation']['bias']);lo,hi=endpoint_box(np.array(data['position']),np.array(data['velocity']),d['cap'],data['acceleration']);lo=np.maximum(lo-bias-.06,0.);hi=np.minimum(hi-bias+.06,[10.,10.,4.]);axes=[np.linspace(x,y,int(np.ceil((y-x)/a.pitch))+1) for x,y in zip(lo,hi)];spacing=np.array([max(np.diff(x),default=0.) for x in axes]);cover=float(np.linalg.norm(spacing)/2);points=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1).reshape(-1,3)
    # Independent unsigned distance formulation: outside the initial body,
    # closest possible positive clearance after an R-distance translation is
    # max(distance_to_box-R, 0). This is sufficient for the positive 1m gate.
    gap=np.maximum(np.maximum(centre-half-points,points-centre-half),0.);distance=np.linalg.norm(gap,axis=1);now=data['frame']['stamp']+data['age'];radius=.8*(now-best['source_stamp']+2.4);upper=float(np.maximum(distance-radius,0.).max()+cover)
    sweep_lo=np.minimum(centre,lo)-half;sweep_hi=np.maximum(centre,hi)+half
    intersections=np.flatnonzero(np.all((sweep_hi>prior.boxes[:,0])&(sweep_lo<prior.boxes[:,1]),axis=1))
    checks=dict(owned_source_explanation=witness is not None,origin_translation_in_bounds=bool(np.all(np.abs(pose)<=.06+1e-9)),endpoint_box_reproduced=bool(np.allclose([lo,hi],bound['endpoint_box'],rtol=0,atol=1e-10)),grid_reproduced=len(points)==bound['grid_points'],upper_bound_reproduced=abs(upper-best['normal_optimistic_upper_m'])<=1e-9,positive_new_refuge_threshold_blocked=upper<1.,all_straight_sweep_boxes_clear_of_static_map=not len(intersections))
    result=dict(scope='Independent unsigned-distance bound check plus conservative static swept-box check. Still a partial source model, not a fully reconstructed scene or executed adversary.',capture_sha256=bound['capture_sha256'],bound_sha256=hashlib.sha256(a.bound.read_bytes()).hexdigest(),checks=checks,passed=all(checks.values()),optimistic_positive_clearance_upper_m=upper,swept_body_outer_box=[sweep_lo.tolist(),sweep_hi.tolist()],intersected_static_boxes=intersections.tolist(),runtime_integration=False)
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
    return 0 if result['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
