from test_room_launch_admission import inputs
from echorescue_nav.room_launch_admission import evaluate
from echorescue_nav.room_preflight_evaluation import assess

def refusal():
    data=inputs(.85)
    return dict(preflight_inputs=data,preflight=evaluate(data),safety_profile='room_traffic_preflight_v20',mission_started=False,preflight_refused=True,steps=0,mission_step_calls=0,reset_count=1,control_trace=[],path_length_m=0.,phase='not_admitted',passed=False,success=False,returned=False,settled=False,beacon_found=False,search_completed=False)

def test_correct_refusal_is_protocol_compliance_but_never_mission_success():
    r=assess(refusal());assert r['preflight_protocol_passed'] and not r['passed']

def test_forged_decision_and_postrefusal_motion_are_rejected():
    r=refusal();r['preflight']['admitted']=True
    assert not assess(r)['preflight_protocol_passed']
    r=refusal();r['mission_step_calls']=1
    assert not assess(r)['preflight_protocol_passed']
    r=refusal();r['passed']=True
    assert not assess(r)['preflight_protocol_passed']
