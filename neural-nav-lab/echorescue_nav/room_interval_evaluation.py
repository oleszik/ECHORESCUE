"""Independent checks for the declared-map envelope; original gates retained."""
import numpy as np
from .room_fast_evaluation import assess as previous_assess
from .room_interval_launch import evaluate,same_decision
from .room_static_prior import expected_hits


def valid_witness(proof,prior):
    try:
        rays=np.asarray(proof['source_rays'],float);ranges=np.asarray(proof['source_ranges'],float);origin=np.asarray(proof['source_origin'],float)
        if origin.shape!=(3,) or rays.shape!=(len(ranges),3) or not 4<=len(ranges)<=512:return False
        if not all(np.isfinite(v).all() for v in [rays,ranges,origin]):return False
        predicted,ids=expected_hits(origin,rays,prior.boxes)
        return bool(proof['supported'] is True and proof['map_sha256']==prior.sha256 and proof['point_count']==len(ranges) and np.all(ids>=0) and np.all((ranges-predicted>=-.06)&(ranges-predicted<=.10)))
    except (KeyError,ValueError,TypeError):return False


def assess(row,prior):
    actual=row.get('preflight',{});expected=evaluate(row.get('preflight_inputs'),prior)
    reproduced=same_decision(actual,expected) and actual.get('map_validation')==expected.get('map_validation') and actual.get('map_retired')==expected.get('map_retired')
    record=row.get('static_map_record',{})
    identity=record.get('sha256')==prior.sha256 and record.get('map_id')==prior.map_id and record.get('boxes')==prior.boxes.tolist()
    proofs=list(actual.get('map_retired',[]))
    for t in row.get('control_trace',[]):proofs.extend(t.get('map_retired',[]))
    witnesses=all(valid_witness(p,prior) for p in proofs)
    if row.get('mission_started') is True:
        adapted=dict(row);adapted['safety_profile']='room_traffic_fast_pause_v18'
        result=previous_assess(adapted);gates=result['gates']
        gates.update(correct_profile=row['safety_profile']=='room_traffic_interval_mapped_v22',map_identity=identity,map_witnesses=witnesses,preflight_recomputed=reproduced and actual.get('admitted') is True,mission_step_count=row.get('mission_step_calls')==row['steps'] and row['steps']>0 and row.get('preflight_refused') is False)
        result['preflight_protocol_passed']=bool(gates['preflight_recomputed'] and gates['mission_step_count'])
        result['passed']=bool(all(gates.values()));return result
    protocol=bool(reproduced and actual.get('admitted') is False and row.get('preflight_refused') is True and row.get('mission_started') is False and row.get('steps')==0 and row.get('mission_step_calls')==0 and row.get('reset_count')==1 and not row.get('control_trace') and row.get('path_length_m')==0 and row.get('phase')=='not_admitted' and all(row.get(k) is False for k in ['passed','success','returned','settled','beacon_found','search_completed']))
    return dict(passed=False,gates=dict(correct_profile=row.get('safety_profile')=='room_traffic_interval_mapped_v22',map_identity=identity,map_witnesses=witnesses,preflight_recomputed=reproduced,zero_step_refusal=protocol,mission_complete=False),preflight_protocol_passed=bool(protocol and identity and witnesses))
