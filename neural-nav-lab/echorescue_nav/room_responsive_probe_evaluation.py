"""Same probe, map, task and timing gates for responsive attention."""
from .room_probe_evaluation import assess as previous_assess


def assess(row,prior):
    adapted=dict(row);adapted['safety_profile']='room_traffic_probe_v24';result=previous_assess(adapted,prior)
    result['gates']['correct_profile']=row.get('safety_profile')=='room_traffic_responsive_probe_v25'
    result['gates']['responsive_attention_enabled']=row.get('probe_sensor',{}).get('selection')=='preempt orphaned ROI for current measured uncertain risk'
    result['passed']=bool(row.get('mission_started') and all(result['gates'].values()));return result
