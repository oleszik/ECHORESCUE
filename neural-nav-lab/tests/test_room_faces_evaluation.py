"""Reject forged face-stationarity witnesses independently of the guard."""
from test_room_background_evaluation import row as background_row
from echorescue_nav.room_faces_evaluation import assess

def row():
    r=background_row();r['safety_profile']='room_traffic_faces_v16';r['control_trace'][0]['face_history_frames']=10;return r

def test_empty_face_history_witnesses_are_valid():
    assert assess(row())['gates']['stationary_face_witnesses']

def test_short_or_future_face_history_is_rejected():
    r=row();t=r['control_trace'][0];t['planner_background_suppressed_count']=1;t['background_suppressed']=[dict(centre=[5.,5.,2.],stamp=-.2,retained=True,support_fraction=1.,reference_mature_stamp=-.1,reference_cutoff=-.05,kind='retained_surface',support_source='cached_observation',surface_observation_stamp=-.2,face_evidence=dict(axis=1,first=-.9,mature=-.1,scans=5,normal_span=.02,tangent_span=.03))]
    assert assess(r)['gates']['stationary_face_witnesses']
    w=t['background_suppressed'][0]['face_evidence'];w['first']=-.3
    assert not assess(r)['gates']['stationary_face_witnesses']
    w['first']=-.9;w['mature']=.2
    assert not assess(r)['gates']['stationary_face_witnesses']

def test_unbounded_history_or_displacement_is_rejected():
    r=row();r['control_trace'][0]['face_history_frames']=17
    assert not assess(r)['gates']['stationary_face_witnesses']
