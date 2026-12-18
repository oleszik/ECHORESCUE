"""The inherited physical/task/admission/accounting gates under the final profile."""
from .room_provisional_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_provisional_v14';result=previous_assess(adapted);result['gates']['correct_profile']=row['safety_profile']=='room_traffic_provisional_jitter_v14g';result['passed']=bool(all(result['gates'].values()));return result
