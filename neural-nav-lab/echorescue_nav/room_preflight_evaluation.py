"""A correct zero-step refusal is not a successful navigation mission."""
from .room_fast_evaluation import assess as previous_assess
from .room_launch_admission import evaluate,same_decision

def assess(row):
    actual=row.get('preflight',{});expected=evaluate(row.get('preflight_inputs'))
    reproduced=same_decision(actual,expected)
    if row.get('mission_started') is True:
        adapted=dict(row);adapted['safety_profile']='room_traffic_fast_pause_v18'
        result=previous_assess(adapted);gates=result['gates']
        gates['correct_profile']=row['safety_profile']=='room_traffic_preflight_v20'
        gates['preflight_recomputed']=reproduced and actual.get('admitted') is True
        gates['mission_step_count']=row.get('mission_step_calls')==row['steps'] and row['steps']>0 and row.get('preflight_refused') is False
        result['preflight_protocol_passed']=bool(gates['preflight_recomputed'] and gates['mission_step_count'])
        result['passed']=bool(all(gates.values()));return result
    protocol=bool(reproduced and actual.get('admitted') is False and row.get('preflight_refused') is True and row.get('mission_started') is False and row.get('steps')==0 and row.get('mission_step_calls')==0 and row.get('reset_count')==1 and not row.get('control_trace') and row.get('path_length_m')==0 and row.get('phase')=='not_admitted' and all(row.get(k) is False for k in ['passed','success','returned','settled','beacon_found','search_completed']))
    gates=dict(correct_profile=row.get('safety_profile')=='room_traffic_preflight_v20',preflight_recomputed=reproduced,zero_step_refusal=protocol,reported_passed=False,mission_complete=False)
    return dict(passed=False,gates=gates,preflight_protocol_passed=bool(protocol and gates['correct_profile']))
