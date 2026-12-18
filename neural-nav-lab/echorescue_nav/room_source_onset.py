"""Offline source evidence and optimistic earlier-detection counterfactuals.

Queries use a terminal source selected in hindsight. Nothing here classifies
or retires a risk online, exposes delayed data to control, or certifies flight.
"""
from types import SimpleNamespace
import numpy as np
from .room_static_prior import expected_hits
from .room_motion_forecast import MotionForecast,Risk
from .room_admission_forecast import AdmissionForecast
from .room_admission_safety import AdmissionShield
from .room_anchor_reachability import assess
from .room_return_region_navigation import return_programs


def signed_source_evidence(proof,boxes):
    rays=np.array(proof['source_rays'],float);ranges=np.array(proof['source_ranges'],float)
    if not len(ranges):return dict(points=0,available=False)
    expected,ids=expected_hits(np.array(proof['source_origin']),rays,boxes)
    residual=ranges-expected
    points=np.array(proof['source_origin'])+rays*ranges[:,None]
    az=np.arctan2(rays[:,1],rays[:,0])
    return dict(available=True,points=len(ranges),below_foreground_limit=int((residual<-.06).sum()),above_background_limit=int((residual>.10).sum()),minimum_residual_m=float(residual.min()),maximum_residual_m=float(residual.max()),vertical_span_m=float(np.ptp(points[:,2])),azimuth_columns=len(np.unique(np.round(az/.005))),nominal_map_box_ids=sorted(set(int(x) for x in ids if x>=0)),supported_by_frozen_rule=bool(proof['supported']))


def local_patch(frame,centre,half,bias,boxes):
    origin=np.array(frame['position'])+frame['offset']-bias
    rays=np.array(frame['rays']);ranges=np.array(frame['ranges'])
    points=origin+rays*ranges[:,None]
    take=np.isfinite(ranges)&(ranges>.1)&(ranges<9.9)&(points[:,2]>.65)&(points[:,2]<3.35)&np.all(np.abs(points-centre)<=half+.06,axis=1)
    expected,_=expected_hits(origin,rays[take],boxes) if take.any() else (np.empty(0),None)
    residual=ranges[take]-expected
    return dict(stamp=frame['stamp'],points=int(take.sum()),below_foreground_limit=int((residual<-.06).sum()),above_background_limit=int((residual>.10).sum()),minimum_residual_m=None if not len(residual) else float(residual.min()),maximum_residual_m=None if not len(residual) else float(residual.max()),scope='Hindsight registered spatial ROI; not runtime track ownership or a moving-object exclusion.')


def optimistic_earlier_recovery(record,source):
    s=record['snapshot'];now=s['now']
    risks=[Risk(np.array(q['centre']),np.array(q['half']),np.array(q['velocity']),q['stamp'],q['uncertain'],q['retained']) for q in s['tracks']]
    # Favourable counterfactual: assume this later source is already detected
    # at this earlier time, with zero base age. Keep every earlier risk too.
    risks.append(Risk(np.array(source['centre']),np.array(source['half']),np.zeros(3),now,True,False))
    engine=AdmissionForecast(MotionForecast(s['position'],now,np.empty((0,3)),risks,[],s['acceleration'],s['unknown_speed']))
    p=engine.base.position;v=np.array(record['velocity']);cap=record['cap']
    history=np.array([q['position'] for q in record.get('refuge_history',[])]).reshape(-1,3)
    anchor=None;reserve_retreat=False
    if len(history):
        distance=np.linalg.norm(history-p,axis=1);reserve=engine.refuge_bounds(history)
        valid=(distance<=1.)&(reserve>=.65);protected=valid&(reserve>=1.)
        if valid.any():
            eligible=protected if protected.any() else valid
            score=-distance if protected.any() else reserve-.2*distance
            index=int(np.argmax(np.where(eligible,score,-np.inf)));anchor=history[index].copy()
            reserve_retreat=bool(distance[index]>.35 or reserve[index]<.9)
    bounds=assess(engine,v,cap,anchor)
    target=p if anchor is None else anchor
    programs=np.concatenate((np.zeros((1,18,3)),return_programs(engine,p,v,target,cap)))
    result=engine.evaluate(programs,v);valid,reserve,error,_=AdmissionShield.admission(SimpleNamespace(engine=engine,cap=cap,anchor=anchor),result,programs)
    if reserve_retreat:valid &= (programs[:,0]@(anchor-p))>=-1e-10
    if bounds['all_admission_branches_ruled_out'] and valid.any():raise ValueError('Optimistic exclusion contradicts candidate')
    return dict(control_number=record['control_number'],now=now,existing_risk_count=len(s['tracks']),counterfactual_risk_count=len(risks),active_optimistic_anchor=anchor is not None,anchor=None if anchor is None else anchor.tolist(),new_refuge_upper_bound_m=bounds['new_refuge']['upper_bound_m'],all_branches_ruled_out=bounds['all_admission_branches_ruled_out'],optimistic_candidate_count=int(valid.sum()),programmes_checked=len(programs),maximum_admitted_reserve_m=None if not valid.any() else float(reserve[valid].max()),scope='Hypothetical zero-age early detection of a terminal source at its later measured centre/half; not an online-available prediction. Original earlier risks retained. Static/raw/cloud constraints and planner observed-space omitted. Passing candidates are not full guard certificates.')
