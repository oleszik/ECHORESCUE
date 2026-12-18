"""Offline exact bound attribution from measured diagnostic forecasts."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_map_forecast import MapForecast
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_static_prior import expected_hits,load_manifest


def contributions(f,point,future):
    p=np.asarray(point);out=[dict(kind='world_boundary',bound=float(np.minimum(p,[10.,10.,4.]-p).min()))]
    if f.point_tree is not None:out.append(dict(kind='raw_and_mapped_solids',bound=float(f.point_tree.query(p-f.position)[0])))
    for i,(stamp,tree,_) in enumerate(f.hazard_trees):out.append(dict(kind='hazard',index=i,bound=float(tree.query(p)[0]-f.unknown_speed*(f.now-stamp+future))))
    for i,q in enumerate(f.tracks):
        duration=f.now-q.stamp+future;centre=q.centre+q.velocity*duration;delta=np.abs(p[:2]-centre[:2])-np.maximum(q.half[:2],[.3,.3])-(f.unknown_speed if q.uncertain else .12)*duration
        bound=np.linalg.norm(np.maximum(delta,0))+min(float(delta.max()),0.)
        out.append(dict(kind='track',index=i,centre=q.centre.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained,bound=float(bound)))
    return sorted(out,key=lambda x:x['bound'])


def analyze(row,prior):
    d=row['diagnostic_records'][-1];raw=d['inputs']['frame'];f=d['forecast'];origin=np.array(raw['position'])+raw['offset']-d['map_validation']['bias'];rays=np.array(raw['rays']);ranges=np.array(raw['ranges']);expected,ids=expected_hits(origin,rays,prior.boxes)
    free=(ranges>.1)&(ranges<9.9)&(expected>.1)&(expected<9.5)&(ranges>expected+.2)
    contradictions=[]
    for i in np.flatnonzero(free):
        point=origin+rays[i]*expected[i];lo,hi=prior.boxes[ids[i]];gaps=np.minimum(point-lo,hi-point);face=int(np.argmin(np.abs(gaps)));tangents=[j for j in range(3) if j!=face]
        contradictions.append(dict(ray_index=int(i),box=int(ids[i]),range=float(ranges[i]),expected=float(expected[i]),mapped_hit=point.tolist(),tangential_edge_distance_m=float(gaps[tangents].min())))
    risks=[Risk(np.array(q['centre']),np.array(q['half']),np.array(q['velocity']),q['stamp'],q['uncertain'],q['retained']) for q in f['tracks']]
    args=(np.array(f['position']),f['now'],np.array(f['points']).reshape(-1,3),risks,[(h['stamp'],np.array(h['points'])) for h in f['hazards']],f['acceleration'],f['unknown_speed'])
    forecast=MapForecast(*args,np.array(f['map_boxes'])) if f['map_boxes'] else MotionForecast(*args)
    engine=AdmissionForecast(forecast);result=engine.evaluate(np.array(d['selected_plan']),np.array(d['inputs']['velocity']));p=result.positions[0,-1].copy();v=result.velocities[0,-1].copy()
    for _ in range(6):p,v=engine.advance(p[None],v[None],np.zeros((1,3)));p=p[0];v=v[0]
    attribution=dict(normal=contributions(engine.base,p,2.4),loss=contributions(engine.loss,p,2.4))
    return dict(seed=row['seed'],steps=row['steps'],diagnostic_timing_valid=False,nominal_contradictions=contradictions,anchor=d['anchor'],selected_terminal_bound=d['terminal_bound'],selected_plan_minimum=float(result.minimum[0]),endpoint_2_4s=p.tolist(),bound_contributions_2_4s=attribution)


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();rows=json.loads(a.results.read_text());out=[analyze(r,load_manifest(a.maps,a.maps_sha256,r['seed'])) for r in rows];a.output.write_text(json.dumps(dict(input_sha256=hashlib.sha256(a.results.read_bytes()).hexdigest(),analyses=out),indent=2)+'\n');print(json.dumps(out))
if __name__=='__main__':main()
