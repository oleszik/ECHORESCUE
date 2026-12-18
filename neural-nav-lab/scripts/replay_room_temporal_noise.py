"""Owned original-patch diagnostic on fixed measured scans; no runtime changes."""
import argparse,hashlib,json
from pathlib import Path
from collections import deque
from types import SimpleNamespace
from dataclasses import asdict
import numpy as np
from scipy.spatial import cKDTree
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_prior import load_manifest,expected_hits
from echorescue_nav.room_interval_safety import MappedShield
from echorescue_nav.room_temporal_noise import classify
from replay_room_refuge_continuity import payload


def align(targets,ids,entry):
    result=np.full(len(targets),np.nan)
    if not entry['ready']:return result
    for box in np.unique(ids):
        if box<0:continue
        source=np.flatnonzero(ids==box);current=np.flatnonzero(entry['ids']==box)
        if not len(current):continue
        distance,index=cKDTree(entry['points'][current]).query(targets[source])
        valid=distance<=.12;result[source[valid]]=entry['residuals'][current[index[valid]]]
    return result


def replay(row,prior):
    owner=SimpleNamespace(prediction_acceleration=3.,proposed_control_plan=None);guard=MappedShield(owner,prior);history=deque(maxlen=24);last=None;records=[];source_ready={}
    for i,d in enumerate(row['diagnostic_records']):
        raw=d['inputs']['frame'];f=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in raw.items()});owner.frame=f;owner.estimated_pos=np.array(d['inputs']['position']);owner.sensor_age=d['inputs']['age'];guard.observe(np.array(d['inputs']['velocity']))
        exact=guard.forecast is not None and payload(guard.forecast)==d.get('forecast')
        if f.stamp!=last:
            origin=f.position+f.offset-guard.map_observation.bias;predicted,ids=expected_hits(origin,f.rays,prior.boxes);valid=np.isfinite(f.ranges)&(f.ranges>.1)&(f.ranges<9.9)&(ids>=0)
            history.append(dict(stamp=f.stamp,ready=guard.map_observation.ready,points=origin+f.rays[valid]*predicted[valid,None],ids=ids[valid],residuals=f.ranges[valid]-predicted[valid]));last=f.stamp
        decisions=[]
        for q in guard.provisional_hypotheses:
            key=(float(q.stamp),tuple(float(v) for v in q.centre));proof=guard.map_proofs.get(key)
            if proof is None or not 4<=proof['point_count']<=512:continue
            if not q.retained and abs(q.stamp-f.stamp)<1e-8:source_ready[key]=guard.map_observation.ready
            rays=np.array(proof['source_rays']);ranges=np.array(proof['source_ranges']);origin=np.array(proof['source_origin']);predicted,ids=expected_hits(origin,rays,prior.boxes);targets=origin+rays*predicted[:,None];points=origin+rays*ranges[:,None]
            eligible=bool(source_ready.get(key,False) and np.ptp(points[:,2])>=.25 and len(np.unique(np.round(np.arctan2(rays[:,1],rays[:,0])/.005)))>=2 and np.all(ids>=0))
            future=[e for e in history if e['stamp']>q.stamp+1e-8][-3:]
            window=np.array([ranges-predicted]+[align(targets,ids,e) for e in future]);stamps=[q.stamp]+[e['stamp'] for e in future]
            moving=any(s.moving for s in guard.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8)
            answer=classify(window,stamps,q.stamp,retained=q.retained,moving=moving,map_ready=guard.map_observation.ready,eligible=eligible)
            decisions.append(dict(centre=q.centre.tolist(),source_stamp=float(q.stamp),retained=bool(q.retained),original_point_count=len(ranges),source_residuals_m=(ranges-predicted).tolist(),future_stamps=stamps[1:],decision=asdict(answer)))
        records.append(dict(control_number=i+1,forecast_exact=exact,decisions=decisions))
    selected=[(r['control_number'],d) for r in records for d in r['decisions'] if d['decision']['supported']]
    return dict(seed=row['seed'],snapshots=len(records),forecasts_exact=sum(r['forecast_exact'] for r in records),additional_patch_occurrences=len(selected),first_additional_control=selected[0][0] if selected else None,records=records)


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();rows=json.loads(a.results.read_text());out=dict(scope='Offline temporal suggestions only; original forecast and safety decisions unchanged; no ground-truth labels in classifier',input_sha256=hashlib.sha256(a.results.read_bytes()).hexdigest(),analyses=[replay(r,load_manifest(a.maps,a.maps_sha256,r['seed'])) for r in rows]);a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps([{k:v for k,v in x.items() if k!='records'} for x in out['analyses']]))
if __name__=='__main__':main()
