"""Original-source correspondence and conservative region visibility, offline."""
import argparse,hashlib,json
from pathlib import Path
from scipy.spatial import cKDTree
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_prior import load_manifest,expected_hits
from echorescue_nav.room_probe_visibility import assess_region


def patch_coverage(proof,frame,prior,bias):
    if proof is None:return dict(available=False)
    rays=np.array(proof['source_rays']);ranges=np.array(proof['source_ranges'])
    if not len(ranges):return dict(available=False)
    origin=np.array(proof['source_origin']);distance,ids=expected_hits(origin,rays,prior.boxes);targets=origin+rays*distance[:,None]
    current=frame.position+frame.offset-np.array(bias);expected,current_ids=expected_hits(current,frame.rays,prior.boxes);residual=frame.ranges-expected
    valid=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)&(residual>=-.06)&(residual<=.10)&(current_ids>=0)
    points=current+frame.rays*expected[:,None];supported=np.zeros(len(targets),bool)
    for box in np.unique(ids):
        if box<0:continue
        source=np.flatnonzero(ids==box);candidate=np.flatnonzero(valid&(current_ids==box))
        if len(candidate):supported[source]=cKDTree(points[candidate]).query(targets[source])[0]<=.12
    return dict(available=True,original_points=len(targets),same_surface_supported_points=int(supported.sum()),all_original_locations_supported=bool(supported.all()))


def analyze(row,prior,pitch):
    casts={round(a['stamp'],8):a for a in row['probe_sensor']['acquisitions']};records=[]
    for d in row['visibility_records']:
        raw=d['inputs']['frame'];frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in raw.items()});prefix=ScanFrame(frame.stamp,frame.position,frame.rays[:1666],frame.ranges[:1666],frame.offset)
        bias=d['map_validation'].get('bias',[0,0,0]);now=frame.stamp+d['inputs']['age'];choice=casts.get(round(frame.stamp,8),{})
        for q in d['hypotheses']:
            if not q['retained'] and d['control_number']!=len(row['visibility_records']):continue
            point=dict(baseline=patch_coverage(q['source_proof'],prefix,prior,bias),probes=patch_coverage(q['source_proof'],frame,prior,bias))
            target=choice.get('target');target_distance=None if target is None else float(np.linalg.norm(np.array(target)-q['centre']))
            regions=[]
            if d['map_validation'].get('ready'):
                for radius in [0.,.01,.25]:
                    regions.append(dict(radius_m=radius,baseline=assess_region(q['centre'],q['half'],q['stamp'],prefix,now,prior.boxes,radius,bias=bias,pitch=pitch),probes=assess_region(q['centre'],q['half'],q['stamp'],frame,now,prior.boxes,radius,bias=bias,pitch=pitch)))
            records.append(dict(control_number=d['control_number'],scan_stamp=frame.stamp,centre=q['centre'],source_stamp=q['stamp'],retained=q['retained'],probe_frame_rays=len(frame.rays),probe_target=target,target_distance_from_hypothesis_m=target_distance,source_patch=point,regions=regions,map_ready=d['map_validation'].get('ready')))
    comparisons=[x for r in records for x in r['regions']];retained=[r for r in records if r['retained']]
    return dict(seed=row['seed'],controls=len(row['visibility_records']),diagnostic_timing_valid=False,selected_hypothesis_snapshots=len(records),retained_snapshots=len(retained),retained_probe_targets_over_1m_away=sum(r['target_distance_from_hypothesis_m'] is not None and r['target_distance_from_hypothesis_m']>1. for r in retained),region_comparisons=len(comparisons),baseline_whole_region_exclusions=sum(x['baseline']['whole_region_excluded'] for x in comparisons),probe_whole_region_exclusions=sum(x['probes']['whole_region_excluded'] for x in comparisons),nominal_probe_holes=sum(x['probes']['nominal_hole_witness'] is not None for x in comparisons),records=records)


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--pitch',type=float,default=.25);a=p.parse_args();rows=json.loads(a.results.read_text());out=dict(scope='Offline visibility/source diagnostic; no uncertainty retirement or flight qualification. Radius-specific sufficient test, not a proof of source-consistent reachable actor existence.',input_sha256=hashlib.sha256(a.results.read_bytes()).hexdigest(),pitch_m=a.pitch,analyses=[analyze(r,load_manifest(a.maps,a.maps_sha256,r['seed']),a.pitch) for r in rows]);a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps([{k:v for k,v in r.items() if k!='records'} for r in out['analyses']]))
if __name__=='__main__':main()
