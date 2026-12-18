import numpy as np
from test_room_faces_evaluation import row as face_row
from echorescue_nav.room_pause_evaluation import assess

def row():
    r=face_row();r['safety_profile']='room_traffic_observation_pause_v17';t=r['control_trace'][0]
    t.update(observation_pause=dict(requested=False,status='idle',started=None,until=None,visited_regions=0),pause_brake_executed=False)
    return r

def test_no_pause_does_not_invent_a_certificate():
    assert assess(row())['gates']['certified_observation_pauses']

def test_executed_pause_requires_zero_plan_and_independent_certificate():
    r=row();t=r['control_trace'][0];t.update(observation_pause=dict(requested=True,status='admissible',started=0.,until=1.2,visited_regions=1),pause_brake_executed=True,clearance_certificate=True,admission_certified=True,selected_control_plan=np.zeros((18,3)).tolist(),safe_command=[0.,0.,0.])
    assert assess(r)['gates']['certified_observation_pauses']
    t['clearance_certificate']=False
    assert not assess(r)['gates']['certified_observation_pauses']
    t['clearance_certificate']=True;t['selected_control_plan'][0][0]=.1
    assert not assess(r)['gates']['certified_observation_pauses']

def test_unbounded_pause_witness_is_rejected():
    r=row();t=r['control_trace'][0];t['observation_pause'].update(requested=True,started=0.,until=12.)
    assert not assess(r)['gates']['certified_observation_pauses']
