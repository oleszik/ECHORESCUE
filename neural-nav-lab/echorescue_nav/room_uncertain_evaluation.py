"""Same physical/mission/bound gates, plus uncertainty and actual scan accounting."""
from .room_refuge_hybrid_evaluation import assess as previous_assess

def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_hybrid_v5'
    result=previous_assess(adapted);gates=result['gates']
    gates['correct_profile']=row['safety_profile']=='room_traffic_uncertain_v6'
    gates['sensor_density']=row.get('sensor_rays')==({'cpu':1666,'native':1664}.get(row['backend']))
    names=['confirmed_motion_tracks','uncertain_motion_tracks','retained_motion_tracks','unclassified_hazard_sets','motion_tracks']
    gates['uncertainty_accounting']=all(all(type(t.get(k)) is int and t[k]>=0 for k in names) and t['confirmed_motion_tracks']+t['uncertain_motion_tracks']==t['motion_tracks'] and t['retained_motion_tracks']<=t['uncertain_motion_tracks'] and t['unclassified_hazard_sets']<=12 for t in row['control_trace'])
    result['passed']=bool(all(gates.values()));return result
