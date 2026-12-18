"""Same physical/mission/bound gates, plus uncertainty and actual scan accounting."""
import numpy as np
from .room_refuge_hybrid_evaluation import assess as previous_assess

def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_hybrid_v5'
    result=previous_assess(adapted);gates=result['gates']
    gates['correct_profile']=row['safety_profile']=='room_traffic_timed_v10'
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
    def timed_contract(t):
        try:plan=np.asarray(t.get('selected_control_plan',[]),float)
        except (TypeError,ValueError):return False
        if plan.shape!=(18,3) or not np.isfinite(plan).all():return False
        if np.max(np.linalg.norm(plan,axis=1))>t['requested_speed_cap']+1e-8 or np.linalg.norm(plan[0]-t['safe_command'])>1e-8 or np.max(np.abs(plan[-6:]))>1e-8:return False
        if t['clearance_status']=='unknown_freshness_hold':return bool(np.max(np.abs(plan))<1e-8 and np.isnan(t['predicted_clearance_m']))
        fields=['normal_plan_clearance_m','loss_plan_clearance_m','terminal_clearance_m','terminal_speed_m_s','planner_terminal_clearance_m','planner_terminal_speed_m_s']
        if not all(np.isfinite(t.get(k,np.nan)) for k in fields):return False
        return bool(min(t['normal_plan_clearance_m'],t['loss_plan_clearance_m'])>=.65-1e-8 and abs(min(t['normal_plan_clearance_m'],t['loss_plan_clearance_m'])-t['predicted_clearance_m'])<=1e-8 and t['terminal_clearance_m']>=.65-1e-8 and t['terminal_speed_m_s']<=.15+1e-8 and abs(t['terminal_clearance_m']-t['planner_terminal_clearance_m'])<=1e-8 and abs(t['terminal_speed_m_s']-t['planner_terminal_speed_m_s'])<=1e-8)
    gates['timed_backup_contract']=all(timed_contract(t) for t in row['control_trace'])
    result['passed']=bool(all(gates.values()));return result
