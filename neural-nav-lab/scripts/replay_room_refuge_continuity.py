"""Shadow replay on fixed measured trajectories, never a counterfactual flight."""
import argparse,json,hashlib
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_prior import load_manifest,expected_hits
from echorescue_nav.room_continuity_safety import ContinuityShield


def payload(f):
    return dict(position=f.position.tolist(),now=f.now,points=f.points.tolist(),tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained) for q in f.tracks],hazards=[dict(stamp=t,points=p.tolist()) for t,p in f.hazards],acceleration=f.acceleration,unknown_speed=f.unknown_speed,map_boxes=getattr(f,'map_boxes',np.empty((0,2,3))).tolist())


def support_details(guard,prior):
    details=[]
    for q in guard.provisional_hypotheses:
        proof=guard.map_proofs.get((float(q.stamp),tuple(float(v) for v in q.centre)))
        entry=dict(centre=q.centre.tolist(),stamp=float(q.stamp),retained=bool(q.retained),proof_available=proof is not None)
        if proof is not None:
            entry.update(supported=proof['supported'],point_count=proof['point_count'])
            rays=np.array(proof['source_rays']);ranges=np.array(proof['source_ranges'])
            if len(ranges):
                predicted,_=expected_hits(np.array(proof['source_origin']),rays,prior.boxes);delta=ranges-predicted;points=np.array(proof['source_origin'])+rays*ranges[:,None]
                entry.update(foreground_outliers=int((delta<-.06).sum()),behind_outliers=int((delta>.10).sum()),range_residual_m=delta.tolist(),height_span_m=float(np.ptp(points[:,2])),azimuth_columns=len(np.unique(np.round(np.arctan2(rays[:,1],rays[:,0])/.005))))
        entry['moving_latch']=any(s.moving for s in guard.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8)
        details.append(entry)
    return details


def replay(row,prior):
    owner=SimpleNamespace(prediction_acceleration=3.,proposed_control_plan=None);guard=ContinuityShield(owner,prior);seen=[];records=[]
    for i,d in enumerate(row['diagnostic_records']):
        data=d['inputs'];raw=data['frame'];owner.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in raw.items()});owner.estimated_pos=np.array(data['position']);owner.sensor_age=data['age'];owner.prediction_acceleration=data['acceleration'];velocity=np.array(data['velocity']);owner.proposed_control_plan=d.get('proposed');guard.observe(velocity)
        if guard.control_pose_reserve>=1.:seen.append(owner.estimated_pos.copy())
        same=guard.forecast is not None and payload(guard.forecast)==d.get('forecast')
        guard.select(d['requested'],velocity);w=guard.continuity_witness
        measured=w['anchor'] is None or any(np.linalg.norm(np.array(w['anchor'])-p)<=1e-8 for p in seen)
        records.append(dict(control_number=i+1,recorded_certified=d['certified'],shadow_certified=guard.certified,forecast_exact=same,anchor_measured=measured,retreat_prioritized=guard.reserve_retreat,continuity=w,provisional_support=support_details(guard,prior),shadow_command=guard.last_command.tolist(),recorded_command=d['selected_plan'][0]))
    return dict(seed=row['seed'],snapshots=len(records),forecast_exact=sum(r['forecast_exact'] for r in records),all_anchors_measured=all(r['anchor_measured'] for r in records),first_shadow_refusal=next((r['control_number'] for r in records if not r['shadow_certified']),None),first_recorded_refusal=next((r['control_number'] for r in records if not r['recorded_certified']),None),records=records)


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();rows=json.loads(a.results.read_text());out=dict(scope='Shadow decisions on fixed recorded measurements; no counterfactual mission or timing qualification',input_sha256=hashlib.sha256(a.results.read_bytes()).hexdigest(),analyses=[replay(r,load_manifest(a.maps,a.maps_sha256,r['seed'])) for r in rows]);a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps([{k:v for k,v in x.items() if k!='records'} for x in out['analyses']]))
if __name__=='__main__':main()
