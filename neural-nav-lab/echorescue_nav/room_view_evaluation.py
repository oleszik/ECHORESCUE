"""Independent executed-view and return/refuge witness checks; prior gates intact."""
import numpy as np
from .room_fast_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_fast_pause_v18'
    result=previous_assess(adapted);gates=result['gates'];gates['correct_profile']=row['safety_profile']=='room_traffic_viewpoint_v19'
    history=[];checks=[]
    for t in row['control_trace']:
        history.append(t['measured_control_position']);w=t.get('viewpoint',{});actual=t.get('viewpoint_executed')
        if type(actual) is not bool:checks.append(False);continue
        if not actual:checks.append(True);continue
        r=t.get('viewpoint_recheck');valid=isinstance(r,dict) and w.get('status') in ['planned','continuing'] and t['clearance_certificate'] and t['admission_certified']
        if not valid:checks.append(False);continue
        for key in ['reserve_m','parallax_rad','max_excursion_m']:
            valid &= np.isfinite(w.get(key,np.nan)) and np.isfinite(r.get(key,np.nan)) and abs(w[key]-r[key])<=1e-8
        if w['status']=='planned':valid &= r['max_excursion_m']>=.08-1e-8 and r['parallax_rad']>=.02-1e-8
        for key in ['origin','peak']:
            a,b=np.asarray(w.get(key,[])),np.asarray(r.get(key,[]));valid &= a.shape==(3,) and b.shape==(3,) and np.allclose(a,b,rtol=0,atol=1e-8)
        origin=np.asarray(w.get('episode_origin',[]));valid &= origin.shape==(3,) and np.isfinite(origin).all()
        if origin.shape==(3,):valid &= np.min(np.linalg.norm(np.asarray(history)-origin,axis=1))<=1e-8
        anchor=w.get('anchor')
        if anchor is None:valid &= r['reserve_m']>=1.-1e-8 and w.get('kind')=='new_refuge'
        else:
            anchor=np.asarray(anchor);valid &= anchor.shape==(3,) and np.isfinite(anchor).all()
            if anchor.shape==(3,):valid &= np.min(np.linalg.norm(np.asarray(history)-anchor,axis=1))<=1e-8
            valid &= np.isfinite(r.get('return_error_m',np.nan)) and r['return_error_m']<=.30+1e-8 and r['reserve_m']>=.65-1e-8
        now=t['control_frame_stamp']+t['control_sensor_age']
        valid &= np.isfinite(w.get('deadline',np.nan)) and np.isfinite(w.get('started',np.nan)) and abs(w['deadline']-w['started']-1.8)<=1e-8 and w['started']-1e-8<=now<w['deadline']+1e-8
        valid &= type(w.get('visited_regions')) is int and 1<=w['visited_regions']<=64
        checks.append(bool(valid))
    gates['certified_viewpoint_witnesses']=all(checks);result['passed']=bool(all(gates.values()));return result
