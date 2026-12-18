"""Identical timed and physical gates; distinct development profile."""
from .room_timed_evaluation import assess as timed_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_timed_v10'
    result=timed_assess(adapted);result['gates']['correct_profile']=row['safety_profile']=='room_traffic_turning_v11'
    result['passed']=bool(all(result['gates'].values()));return result
