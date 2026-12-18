"""Same task/physics gates, including object-owned surface timestamp witnesses."""
import numpy as np
from .room_background_evaluation import assess as previous_assess

def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_background_v15';result=previous_assess(adapted);gates=result['gates'];gates['correct_profile']=row['safety_profile']=='room_traffic_background_patches_v15b'
    gates['owned_surface_witnesses']=all(q.get('support_source') in ['current_observation','cached_observation'] and np.isfinite(q.get('surface_observation_stamp',np.nan)) and abs(q['surface_observation_stamp']-q['stamp'])<=1e-8 and (q['support_source']!='cached_observation' or q['retained']) for t in row['control_trace'] for q in t['background_suppressed'])
    result['passed']=bool(all(gates.values()));return result
