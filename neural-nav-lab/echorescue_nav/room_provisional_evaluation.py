"""All inherited physical/admission gates, plus provisional risk accounting."""
import numpy as np
from .room_reserve_evaluation import assess as previous_assess

def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_reserve_v13';result=previous_assess(adapted);gates=result['gates'];gates['correct_profile']=row['safety_profile']=='room_traffic_provisional_v14'
    def account(t):
        names=['provisional_uncertain_tracks','provisional_retained_tracks','planner_provisional_uncertain_tracks','planner_provisional_retained_tracks']
        if not all(type(t.get(k)) is int and t[k]>=0 for k in names):return False
        if not (t[names[0]]==t[names[2]]<=t['uncertain_motion_tracks'] and t[names[1]]==t[names[3]]<=t[names[0]]):return False
        rows=t.get('provisional_hypotheses',[])
        if len(rows)!=t[names[0]] or sum(q['retained'] for q in rows)!=t[names[1]]:return False
        for q in rows:
            if not (np.isfinite(q['stamp']) and 0<=t['control_frame_stamp']+t['control_sensor_age']-q['stamp']<=.8+1e-8 and type(q['retained']) is bool and q['retained']==(q['stamp']<t['control_frame_stamp']-.05)):return False
            c=np.asarray(q['centre']);h=np.asarray(q['half'])
            if c.shape!=(3,) or h.shape!=(3,) or not np.isfinite(c).all() or not np.isfinite(h).all() or not np.all(h>=[.5,.5,.4]):return False
        return True
    gates['provisional_risk_accounting']=all(account(t) for t in row['control_trace']);result['passed']=bool(all(gates.values()));return result
