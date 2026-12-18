"""The strict profile never accepts current-object retirement witnesses."""
from test_room_faces_evaluation import row as face_row
from echorescue_nav.room_faces_strict_evaluation import assess

def test_strict_witness_requires_retained_owned_face():
    r=face_row();r['safety_profile']='room_traffic_faces_strict_v16b'
    assert assess(r)['gates']['retained_face_only']
    q=dict(retained=False,support_source='current_observation',face_evidence={})
    r['control_trace'][0]['background_suppressed']=[q]
    # Inspect the strict gate independently of the already invalid age fields.
    assert not assess(r)['gates']['retained_face_only']
    q.update(retained=True,support_source='cached_observation')
    assert assess(r)['gates']['retained_face_only']
    del q['face_evidence']
    assert not assess(r)['gates']['retained_face_only']
