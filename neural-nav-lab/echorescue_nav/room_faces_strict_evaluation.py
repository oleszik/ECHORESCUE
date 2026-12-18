"""Face evidence can retire retained, unobserved provisional patches only."""
from .room_faces_evaluation import assess as previous_assess
def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_faces_v16'
    result=previous_assess(adapted);gates=result['gates']
    gates['correct_profile']=row['safety_profile']=='room_traffic_faces_strict_v16b'
    gates['retained_face_only']=all(q.get('retained') is True and q.get('support_source')=='cached_observation' and 'face_evidence' in q for t in row['control_trace'] for q in t['background_suppressed'])
    result['passed']=bool(all(gates.values()));return result
