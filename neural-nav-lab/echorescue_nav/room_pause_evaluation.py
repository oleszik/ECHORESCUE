"""Independent audit of observation-pause claims, with all prior safety gates."""
import numpy as np
from .room_faces_strict_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_faces_strict_v16b'
    result=previous_assess(adapted);gates=result['gates']
    gates['correct_profile']=row['safety_profile']=='room_traffic_observation_pause_v17'
    def valid(t):
        w=t.get('observation_pause',{});actual=t.get('pause_brake_executed')
        if type(actual) is not bool or type(w.get('requested')) is not bool:return False
        if type(w.get('visited_regions')) is not int or not 0<=w['visited_regions']<=64:return False
        if w['requested']:
            a,b=w.get('started'),w.get('until')
            if a is None or b is None or not np.isfinite([a,b]).all() or abs(b-a-1.2)>1e-8:return False
        if actual:
            return bool(w['requested'] and w.get('status')=='admissible' and t['clearance_certificate'] and t['admission_certified'] and np.all(np.abs(t['selected_control_plan'])<1e-8) and np.linalg.norm(t['safe_command'])<1e-8)
        return True
    gates['certified_observation_pauses']=all(valid(t) for t in row['control_trace'])
    result['passed']=bool(all(gates.values()));return result
