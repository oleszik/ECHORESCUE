"""The inherited physical/task/admission/accounting gates under the frozen candidate."""
from .room_provisional_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_provisional_v14';result=previous_assess(adapted);result['gates']['correct_profile']=row['safety_profile']=='room_traffic_provisional_robust_v14h';result['passed']=bool(all(result['gates'].values()));return result
