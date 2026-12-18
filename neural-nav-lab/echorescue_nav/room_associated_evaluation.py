"""Same physical/mission/bound gates, plus uncertainty and actual scan accounting."""
import numpy as np
from .room_refuge_hybrid_evaluation import assess as previous_assess

def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_hybrid_v5'
    result=previous_assess(adapted);gates=result['gates']
    gates['correct_profile']=row['safety_profile']=='room_traffic_associated_v9'
    gates['sensor_density']=row.get('sensor_rays')==({'cpu':1666,'native':1664}.get(row['backend']))
    names=['confirmed_motion_tracks','uncertain_motion_tracks','retained_motion_tracks','unclassified_hazard_sets','motion_tracks']
    gates['uncertainty_accounting']=all(all(type(t.get(k)) is int and t[k]>=0 for k in names) and t['confirmed_motion_tracks']+t['uncertain_motion_tracks']==t['motion_tracks'] and t['retained_motion_tracks']<=t['uncertain_motion_tracks'] and t['unclassified_hazard_sets']<=12 for t in row['control_trace'])
    def same_bound(t):
        a=t.get('planner_rechecked_clearance_m',np.nan);b=t['predicted_clearance_m']
        if np.isfinite(a) and np.isfinite(b):return bool(abs(a-b)<=1e-8)
        return bool(np.isnan(a) and np.isnan(b) and t['clearance_status']=='unknown_freshness_hold' and np.linalg.norm(t['safe_command'])<1e-9)
    gates['shared_forecast_bounds']=all(same_bound(t) for t in row['control_trace'])
    gates['independent_risk_accounting']=all(all(type(t.get(p)) is int and t[p]==t[q] for p,q in [('planner_confirmed_tracks','confirmed_motion_tracks'),('planner_uncertain_tracks','uncertain_motion_tracks'),('planner_hazard_sets','unclassified_hazard_sets')]) for t in row['control_trace'])
    gates['certified_planned_wait']=all(type(t.get('planner_wait_certified')) is bool and (not t['planner_wait_certified'] or (t['planner_clearance_certificate'] and t['clearance_certificate'] and t.get('planner_motion_hold_clearance_m',np.nan)>=1. and t.get('actual_motion_hold_clearance_m',np.nan)>=1. and t['planner_hold_clearance_m']>=.65 and t['predicted_hold_clearance_m']>=.65)) for t in row['control_trace'])
    result['passed']=bool(all(gates.values()));return result
