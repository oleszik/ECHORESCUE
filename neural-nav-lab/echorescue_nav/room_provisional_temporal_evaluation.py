"""The same unchanged physical/task/admission and provisional-ledger gates."""
from .room_provisional_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_provisional_v14';result=previous_assess(adapted);result['gates']['correct_profile']=row['safety_profile']=='room_traffic_provisional_temporal_v14e';result['passed']=bool(all(result['gates'].values()));return result
