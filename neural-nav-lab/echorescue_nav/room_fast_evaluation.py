"""The same pause, warning, physics, task and compute acceptance gates."""
from .room_pause_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_observation_pause_v17'
    result=previous_assess(adapted);result['gates']['correct_profile']=row['safety_profile']=='room_traffic_fast_pause_v18'
    result['gates']['accelerated_tracker_active']=all(t.get('accelerated_tracker') is True for t in row['control_trace'])
    result['passed']=bool(all(result['gates'].values()));return result
