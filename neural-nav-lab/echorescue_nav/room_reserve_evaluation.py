"""Same admission/physical/deadline gates, plus early-retreat direction."""
import numpy as np
from .room_admission_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_admission_v12';result=previous_assess(adapted);gates=result['gates'];gates['correct_profile']=row['safety_profile']=='room_traffic_reserve_v13'
    gates['early_retreat_direction']=all(type(t.get('reserve_retreat_mode')) is bool and (not t['reserve_retreat_mode'] or (t['admission_anchor'] is not None and np.dot(t['safe_command'],np.asarray(t['admission_anchor'])-t['measured_control_position'])>=-1e-8)) for t in row['control_trace'])
    result['passed']=bool(all(gates.values()));return result
