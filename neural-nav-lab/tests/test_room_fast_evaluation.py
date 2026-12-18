from test_room_pause_evaluation import row as pause_row
from echorescue_nav.room_fast_evaluation import assess

def test_accelerated_tracker_must_be_active():
    r=pause_row();r['safety_profile']='room_traffic_fast_pause_v18'
    assert not assess(r)['gates']['accelerated_tracker_active']
    r['control_trace'][0]['accelerated_tracker']=True
    assert assess(r)['gates']['accelerated_tracker_active']

def test_fast_profile_preserves_refuge_and_pause_gates():
    r=pause_row();r['safety_profile']='room_traffic_fast_pause_v18';r['control_trace'][0]['accelerated_tracker']=True
    result=assess(r)
    for k in ['refuge_admission','independent_admission_bounds','certified_observation_pauses','observed_compute_deadline','retained_face_only']:
        assert k in result['gates']
